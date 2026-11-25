/*
 * UDF (ECMA-167 / OSTA UDF 1.02 - 2.60), read-only
 *
 * Supported: type 1 (physical) partition maps, sparable partitions (as physical: the sparing table is ignored,
 * which is right for discs without remapped packets) and metadata partitions (UDF 2.50+, BD). File entries and
 * extended file entries with short, long and extended allocation descriptors, continuation extents and embedded
 * data. Not supported: virtual partitions (VAT, incrementally written CD-R/DVD-R), strategy 4096 ICB chains
 * beyond the first entry, named streams.
 *
 * SPDX-FileCopyrightText: 2026 Andre Bernet
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdlib.h>
#include <string.h>
#include <inttypes.h>
#include <sys/param.h>
#include "esp_check.h"
#include "esp_log.h"
#include "atapi_fs_private.h"

static const char *TAG = "atapi_fs";

/* Descriptor tag identifiers */
#define TAG_PVD     1
#define TAG_AVDP    2
#define TAG_PD      5
#define TAG_LVD     6
#define TAG_TD      8
#define TAG_FSD     256
#define TAG_FID     257
#define TAG_AED     258
#define TAG_FE      261
#define TAG_EFE     266

#define AVDP_LBA    256
#define VDS_MAX     64     /* sectors of a volume descriptor sequence we look at */
#define AED_MAX     1024   /* allocation extent descriptors per file */
#define NAME_MAX_UTF8 768

#define FID_HIDDEN  0x01
#define FID_DIR     0x02
#define FID_DELETED 0x04
#define FID_PARENT  0x08

#define ICB_FILETYPE_DIR 4

static inline uint16_t le16(const uint8_t *p)
{
    return p[0] | (p[1] << 8);
}

static inline uint32_t le32(const uint8_t *p)
{
    return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline uint64_t le64(const uint8_t *p)
{
    return le32(p) | ((uint64_t)le32(p + 4) << 32);
}

/** Check a descriptor tag: identifier, checksum and (if @p loc != UINT32_MAX) the recorded location */
static bool tag_ok(const uint8_t *d, uint16_t id, uint32_t loc)
{
    uint8_t sum = 0;
    for (int i = 0; i < 16; i++) {
        if (i != 4) {
            sum += d[i];
        }
    }
    return sum == d[4] && le16(d) == id && (loc == UINT32_MAX || le32(d + 12) == loc);
}

/** OSTA CS0 compressed Unicode (d[0] = compression ID 8 or 16) to UTF-8 */
static size_t cs0_to_utf8(const uint8_t *d, size_t n, char *out, size_t cap)
{
    size_t pos = 0;
    out[0] = '\0';
    if (n == 0) {
        return 0;
    }
    uint8_t comp = d[0];
    if (comp == 8 || comp == 254) {
        for (size_t i = 1; i < n; i++) {
            pos = fs_utf8_put(out, cap, pos, d[i]);
        }
    } else if (comp == 16 || comp == 255) {
        for (size_t i = 1; i + 1 < n; i += 2) {
            uint32_t cp = (d[i] << 8) | d[i + 1];
            if (cp >= 0xD800 && cp < 0xDC00 && i + 3 < n) {
                uint32_t lo = (d[i + 2] << 8) | d[i + 3];
                if (lo >= 0xDC00 && lo < 0xE000) {
                    cp = 0x10000 + ((cp - 0xD800) << 10) + (lo - 0xDC00);
                    i += 2;
                }
            }
            pos = fs_utf8_put(out, cap, pos, cp);
        }
    }
    return pos;
}

/** dstring: CS0 in a fixed field whose last byte is the used length */
static void dstring(const uint8_t *d, size_t field, char *out, size_t cap)
{
    size_t used = MIN((size_t)d[field - 1], field - 1);
    cs0_to_utf8(d, used, out, cap);
}

static int64_t udf_time(const uint8_t *t)
{
    uint16_t tz = le16(t);
    int year = (int16_t)le16(t + 2);
    if (t[4] < 1 || t[4] > 12 || t[5] < 1 || t[5] > 31) {
        return 0;
    }
    int64_t s = fs_days_from_civil(year, t[4], t[5]) * 86400 + t[6] * 3600 + t[7] * 60 + t[8];
    int16_t off = tz & 0x0FFF;
    if (off & 0x0800) {
        off |= 0xF000; /* sign extend 12 bits */
    }
    if ((tz >> 12) == 1 && off != -2047) {
        s -= off * 60; /* local time with an offset from UTC in minutes */
    }
    return s;
}

/* ------------------------------------------------------------------------ */
/* Partitions                                                               */
/* ------------------------------------------------------------------------ */

/**
 * Absolute LBA of logical block @p lbn in partition (map) @p partref, and how many bytes from there are contiguous
 * on the disc (metadata partitions are files themselves and can be fragmented).
 */
static esp_err_t translate(atapi_fs_handle_t fs, uint16_t partref, uint32_t lbn, uint32_t *lba, uint64_t *run)
{
    if (partref >= fs->n_part) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    const udf_part_t *p = &fs->part[partref];
    if (p->kind == UDF_PART_PHYSICAL) {
        *lba = p->start + lbn;
        *run = UINT64_MAX;
        return ESP_OK;
    }
    uint64_t off = (uint64_t)lbn * FS_SECTOR, start = 0;
    for (uint32_t i = 0; i < p->n_meta; i++) {
        const fs_extent_t *e = &p->meta[i];
        if (off < start + e->len) {
            if (e->zero) {
                return ESP_ERR_INVALID_RESPONSE;
            }
            *lba = e->lba + (off - start) / FS_SECTOR;
            *run = e->len - (off - start);
            return ESP_OK;
        }
        start += e->len;
    }
    return ESP_ERR_INVALID_RESPONSE;
}

/** Add an extent given in partition terms to @p node, split where the partition mapping isn't contiguous */
static esp_err_t add_mapped(atapi_fs_handle_t fs, fs_node_t *node, uint16_t partref, uint32_t lbn, uint32_t len,
                            bool zero)
{
    if (zero) {
        return fs_node_add_extent(node, 0, len, true);
    }
    while (len) {
        uint32_t lba;
        uint64_t run;
        esp_err_t err = translate(fs, partref, lbn, &lba, &run);
        if (err != ESP_OK) {
            return err;
        }
        uint32_t n = MIN((uint64_t)len, run);
        err = fs_node_add_extent(node, lba, n, false);
        if (err != ESP_OK) {
            return err;
        }
        lbn += (n + FS_SECTOR - 1) / FS_SECTOR;
        len -= n;
    }
    return ESP_OK;
}

/* ------------------------------------------------------------------------ */
/* File entries                                                             */
/* ------------------------------------------------------------------------ */

/** Parse allocation descriptors of type @p ad_type (0 short, 1 long, 2 extended) into @p node */
static esp_err_t parse_ads(atapi_fs_handle_t fs, fs_node_t *node, uint16_t icb_part, int ad_type,
                           const uint8_t *ads, size_t ad_len)
{
    const size_t ad_size = ad_type == 0 ? 8 : ad_type == 1 ? 16 : 20;
    uint8_t *aed = NULL; /* continuation sector */
    esp_err_t err = ESP_OK;
    int hops = 0;

    for (size_t p = 0; p + ad_size <= ad_len;) {
        const uint8_t *a = ads + p;
        uint32_t raw = le32(a);
        uint32_t type = raw >> 30;
        uint32_t len = raw & 0x3FFFFFFF;
        uint32_t lbn;
        uint16_t part;
        if (ad_type == 0) {
            lbn = le32(a + 4);
            part = icb_part;
        } else if (ad_type == 1) {
            lbn = le32(a + 4);
            part = le16(a + 8);
        } else {
            lbn = le32(a + 12);
            part = le16(a + 16);
        }
        if (len == 0) {
            break; /* end of the descriptors */
        }
        p += ad_size;
        if (type == 3) {
            /* the next descriptors are in an allocation extent descriptor */
            if (++hops > AED_MAX) {
                err = ESP_ERR_INVALID_RESPONSE;
                break;
            }
            if (!aed && !(aed = fs_malloc(FS_SECTOR))) {
                err = ESP_ERR_NO_MEM;
                break;
            }
            uint32_t lba;
            uint64_t run;
            err = translate(fs, part, lbn, &lba, &run);
            if (err == ESP_OK) {
                err = fs_read_sectors(fs, lba, 1, aed);
            }
            if (err == ESP_OK && !tag_ok(aed, TAG_AED, lbn)) {
                err = ESP_ERR_INVALID_RESPONSE;
            }
            if (err != ESP_OK) {
                break;
            }
            ads = aed + 24;
            ad_len = MIN((size_t)le32(aed + 20), (size_t)FS_SECTOR - 24);
            p = 0;
            continue;
        }
        err = add_mapped(fs, node, part, lbn, len, type != 0);
        if (err != ESP_OK) {
            break;
        }
    }
    free(aed);
    return err;
}

esp_err_t udf_read_node(atapi_fs_handle_t fs, uint16_t partref, uint32_t lbn, fs_node_t *node)
{
    memset(node, 0, sizeof(*node));
    uint32_t lba;
    uint64_t run;
    esp_err_t err = translate(fs, partref, lbn, &lba, &run);
    if (err == ESP_OK) {
        err = fs_read_sectors(fs, lba, 1, fs->sector);
    }
    if (err != ESP_OK) {
        return err;
    }
    const uint8_t *d = fs->sector;
    bool efe = tag_ok(d, TAG_EFE, lbn);
    if (!efe && !tag_ok(d, TAG_FE, lbn)) {
        ESP_LOGD(TAG, "No file entry at partition %u block %"PRIu32" (tag %u)", partref, lbn, le16(d));
        return ESP_ERR_INVALID_RESPONSE;
    }
    uint16_t strategy = le16(d + 16 + 4);
    if (strategy != 4 && strategy != 4096) {
        ESP_LOGW(TAG, "ICB strategy %u not supported", strategy);
        return ESP_ERR_NOT_SUPPORTED;
    }
    uint8_t file_type = d[16 + 11];
    uint16_t icb_flags = le16(d + 16 + 18);
    node->is_dir = file_type == ICB_FILETYPE_DIR;
    node->size = le64(d + 56);
    node->mtime = udf_time(d + (efe ? 92 : 84));
    uint32_t l_ea = le32(d + (efe ? 208 : 168));
    uint32_t l_ad = le32(d + (efe ? 212 : 172));
    size_t ad_off = (efe ? 216 : 176) + (size_t)l_ea;
    if (ad_off > FS_SECTOR || l_ad > FS_SECTOR - ad_off) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    node->key = lba + 1;

    int ad_type = icb_flags & 7;
    if (ad_type == 3) {
        /* data embedded in the file entry */
        node->size = MIN(node->size, (uint64_t)l_ad);
        node->inline_data = fs_malloc(MAX(l_ad, 1));
        if (!node->inline_data) {
            return ESP_ERR_NO_MEM;
        }
        memcpy(node->inline_data, d + ad_off, node->size);
        return ESP_OK;
    }
    if (ad_type > 2) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    /* fs->sector is reused when following continuation extents: copy the descriptors */
    uint8_t *ads = fs_malloc(MAX(l_ad, 1));
    if (!ads) {
        return ESP_ERR_NO_MEM;
    }
    memcpy(ads, d + ad_off, l_ad);
    err = parse_ads(fs, node, partref, ad_type, ads, l_ad);
    free(ads);
    if (err != ESP_OK) {
        fs_node_free(node);
    }
    return err;
}

/* ------------------------------------------------------------------------ */
/* Directories                                                              */
/* ------------------------------------------------------------------------ */

esp_err_t udf_parse_dir(atapi_fs_handle_t fs, const uint8_t *data, size_t len, fs_list_t *list)
{
    char *name = malloc(NAME_MAX_UTF8);
    if (!name) {
        return ESP_ERR_NO_MEM;
    }
    esp_err_t err = ESP_OK;
    for (size_t pos = 0; pos + 38 <= len;) {
        const uint8_t *f = data + pos;
        if (le16(f) != TAG_FID) {
            if (le16(f) != 0) {
                ESP_LOGW(TAG, "Unexpected tag %u in a directory at offset %u", le16(f), (unsigned)pos);
            }
            break;
        }
        uint8_t chars = f[18];
        uint8_t l_fi = f[19];
        uint16_t l_iu = le16(f + 36);
        size_t total = (38 + (size_t)l_iu + l_fi + 3) & ~(size_t)3;
        if (pos + total > len) {
            break;
        }
        if (!(chars & (FID_DELETED | FID_PARENT)) && l_fi > 0) {
            size_t name_len = cs0_to_utf8(f + 38 + l_iu, l_fi, name, NAME_MAX_UTF8);
            fs_entry_t e = {
                .is_dir = (chars & FID_DIR) != 0,
                .icb_lbn = le32(f + 24),
                .partref = le16(f + 28),
            };
            err = fs_list_add(list, name, name_len, &e, NULL, 0);
            if (err != ESP_OK) {
                break;
            }
        }
        pos += total;
    }
    free(name);
    return err;
}

/* ------------------------------------------------------------------------ */
/* Mount                                                                    */
/* ------------------------------------------------------------------------ */

/** Find the anchor volume descriptor pointer: sector 256 of the session, or 256 before the end, or the end */
static esp_err_t find_avdp(atapi_fs_handle_t fs, uint32_t session, uint32_t last_lba, uint8_t *buf)
{
    uint32_t cand[3] = {session + AVDP_LBA, 0, 0};
    int n = 1;
    if (last_lba > session + 2 * AVDP_LBA) {
        cand[n++] = last_lba - AVDP_LBA;
        cand[n++] = last_lba;
    }
    esp_err_t err = ESP_ERR_NOT_FOUND;
    for (int i = 0; i < n; i++) {
        esp_err_t e = fs_read_sectors(fs, cand[i], 1, buf);
        if (e == ESP_OK && tag_ok(buf, TAG_AVDP, cand[i])) {
            return ESP_OK;
        }
        if (i == 0 && e != ESP_OK) {
            err = e; /* a read error on the main location is worth reporting, a miss at the end isn't */
        }
    }
    return err;
}

typedef struct {
    uint8_t lvd[FS_SECTOR];
    uint32_t lvd_seq;
    bool have_lvd;
    struct {
        uint16_t number;
        uint32_t start, length, seq;
    } pd[FS_MAX_PARTITIONS];
    int n_pd;
    char pvd_label[128];
} vds_t;

static esp_err_t read_vds(atapi_fs_handle_t fs, uint32_t loc, uint32_t len, vds_t *v)
{
    uint32_t n = MIN(len / FS_SECTOR, (uint32_t)VDS_MAX);
    for (uint32_t i = 0; i < n; i++) {
        esp_err_t err = fs_read_sectors(fs, loc + i, 1, fs->sector);
        if (err != ESP_OK) {
            return err;
        }
        const uint8_t *d = fs->sector;
        uint16_t id = le16(d);
        if (!tag_ok(d, id, loc + i)) {
            break;
        }
        uint32_t seq = le32(d + 16);
        if (id == TAG_TD) {
            break;
        } else if (id == TAG_PVD && !v->pvd_label[0]) {
            dstring(d + 24, 32, v->pvd_label, sizeof(v->pvd_label));
        } else if (id == TAG_LVD && (!v->have_lvd || seq >= v->lvd_seq)) {
            memcpy(v->lvd, d, FS_SECTOR);
            v->lvd_seq = seq;
            v->have_lvd = true;
        } else if (id == TAG_PD) {
            uint16_t num = le16(d + 22);
            int k;
            for (k = 0; k < v->n_pd && v->pd[k].number != num; k++) {
            }
            if (k == v->n_pd) {
                if (v->n_pd == FS_MAX_PARTITIONS) {
                    continue;
                }
                v->n_pd++;
            } else if (seq < v->pd[k].seq) {
                continue;
            }
            v->pd[k].number = num;
            v->pd[k].start = le32(d + 188);
            v->pd[k].length = le32(d + 192);
            v->pd[k].seq = seq;
        }
    }
    return ESP_OK;
}

static int find_pd(const vds_t *v, uint16_t number)
{
    for (int i = 0; i < v->n_pd; i++) {
        if (v->pd[i].number == number) {
            return i;
        }
    }
    return -1;
}

/** Index of a physical partition entry for partition @p number, added after the maps if there's none */
static int physical_partref(atapi_fs_handle_t fs, const vds_t *v, uint16_t number)
{
    for (int i = 0; i < fs->n_part; i++) {
        if (fs->part[i].kind == UDF_PART_PHYSICAL && fs->part[i].number == number) {
            return i;
        }
    }
    int k = find_pd(v, number);
    if (k < 0 || fs->n_part == FS_MAX_PARTITIONS) {
        return -1;
    }
    fs->part[fs->n_part] = (udf_part_t) {
        .kind = UDF_PART_PHYSICAL, .number = number, .start = v->pd[k].start, .length = v->pd[k].length,
    };
    return fs->n_part++;
}

/** Load the metadata file (its extents) of metadata partition entry @p i; the mirror if the main one is bad */
static esp_err_t load_metadata(atapi_fs_handle_t fs, const vds_t *v, int i, uint32_t file_lbn, uint32_t mirror_lbn)
{
    int phys = physical_partref(fs, v, fs->part[i].number);
    if (phys < 0) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    esp_err_t err = ESP_FAIL;
    const uint32_t locs[2] = {file_lbn, mirror_lbn};
    for (int k = 0; k < 2 && err != ESP_OK; k++) {
        if (k == 1 && (mirror_lbn == UINT32_MAX || mirror_lbn == file_lbn)) {
            break;
        }
        fs_node_t meta;
        err = udf_read_node(fs, phys, locs[k], &meta);
        if (err == ESP_OK) {
            if (meta.inline_data || !meta.n_ext) {
                fs_node_free(&meta);
                err = ESP_ERR_INVALID_RESPONSE;
            } else {
                fs->part[i].meta = meta.ext;
                fs->part[i].n_meta = meta.n_ext;
                meta.ext = NULL;
                fs_node_free(&meta);
            }
        }
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Metadata %s file unreadable: %s", k ? "mirror" : "main", esp_err_to_name(err));
        }
    }
    return err;
}

esp_err_t udf_mount(atapi_fs_handle_t fs, uint32_t session, uint32_t last_lba)
{
    vds_t *v = fs_malloc(sizeof(*v));
    if (!v) {
        return ESP_ERR_NO_MEM;
    }
    memset(v, 0, sizeof(*v));
    esp_err_t err = find_avdp(fs, session, last_lba, fs->sector);
    if (err != ESP_OK) {
        goto out;
    }
    const uint32_t main_len = le32(fs->sector + 16), main_loc = le32(fs->sector + 20);
    const uint32_t res_len = le32(fs->sector + 24), res_loc = le32(fs->sector + 28);
    err = read_vds(fs, main_loc, main_len, v);
    if (err != ESP_OK || !v->have_lvd || !v->n_pd) {
        ESP_LOGW(TAG, "Main volume descriptor sequence unusable, trying the reserve");
        memset(v, 0, sizeof(*v));
        err = read_vds(fs, res_loc, res_len, v);
    }
    if (err == ESP_OK && (!v->have_lvd || !v->n_pd)) {
        err = ESP_ERR_INVALID_RESPONSE;
    }
    if (err != ESP_OK) {
        goto out;
    }

    const uint8_t *lvd = v->lvd;
    if (le32(lvd + 212) != FS_SECTOR) {
        ESP_LOGW(TAG, "UDF logical block size %"PRIu32" not supported", le32(lvd + 212));
        err = ESP_ERR_NOT_SUPPORTED;
        goto out;
    }

    /* Partition maps */
    uint32_t n_maps = le32(lvd + 268);
    uint32_t mt_len = MIN(le32(lvd + 264), (uint32_t)(FS_SECTOR - 440));
    struct {
        int idx;
        uint32_t file, mirror;
    } meta[FS_MAX_PARTITIONS];
    int n_meta = 0;
    size_t p = 0;
    for (uint32_t m = 0; m < n_maps && p + 2 <= mt_len; m++) {
        const uint8_t *pm = lvd + 440 + p;
        uint8_t type = pm[0], len = pm[1];
        if (len < 2 || p + len > mt_len || fs->n_part == FS_MAX_PARTITIONS) {
            err = ESP_ERR_INVALID_RESPONSE;
            goto out;
        }
        p += len;
        udf_part_t *part = &fs->part[fs->n_part];
        if (type == 1 && len >= 6) {
            part->number = le16(pm + 4);
        } else if (type == 2 && len >= 64) {
            const char *ident = (const char *)pm + 5;
            part->number = le16(pm + 38);
            if (strncmp(ident, "*UDF Metadata Partition", 23) == 0) {
                part->kind = UDF_PART_METADATA;
                meta[n_meta].idx = fs->n_part;
                meta[n_meta].file = le32(pm + 40);
                meta[n_meta].mirror = le32(pm + 44);
                n_meta++;
            } else if (strncmp(ident, "*UDF Sparable Partition", 23) == 0) {
                /* treated as physical: on a finalized disc without defects the sparing table is empty */
            } else if (strncmp(ident, "*UDF Virtual Partition", 22) == 0) {
                ESP_LOGW(TAG, "UDF virtual partition (VAT) not supported");
                err = ESP_ERR_NOT_SUPPORTED;
                goto out;
            } else {
                ESP_LOGW(TAG, "Unknown UDF partition map \"%.23s\"", ident);
                err = ESP_ERR_NOT_SUPPORTED;
                goto out;
            }
        } else {
            err = ESP_ERR_INVALID_RESPONSE;
            goto out;
        }
        if (part->kind == UDF_PART_PHYSICAL) {
            int k = find_pd(v, part->number);
            if (k < 0) {
                ESP_LOGW(TAG, "No partition descriptor for partition %u", part->number);
                err = ESP_ERR_INVALID_RESPONSE;
                goto out;
            }
            part->start = v->pd[k].start;
            part->length = v->pd[k].length;
        }
        fs->n_part++;
    }
    const int n_maps_parsed = fs->n_part;
    for (int i = 0; i < n_meta; i++) {
        err = load_metadata(fs, v, meta[i].idx, meta[i].file, meta[i].mirror);
        if (err != ESP_OK) {
            goto out;
        }
    }

    /* File set descriptor -> root directory */
    uint32_t fsd_lbn = le32(lvd + 252);
    uint16_t fsd_part = le16(lvd + 256);
    if (fsd_part >= n_maps_parsed) {
        err = ESP_ERR_INVALID_RESPONSE;
        goto out;
    }
    uint32_t lba;
    uint64_t run;
    err = translate(fs, fsd_part, fsd_lbn, &lba, &run);
    if (err == ESP_OK) {
        err = fs_read_sectors(fs, lba, 1, fs->sector);
    }
    if (err == ESP_OK && !tag_ok(fs->sector, TAG_FSD, fsd_lbn)) {
        ESP_LOGW(TAG, "No file set descriptor at partition %u block %"PRIu32, fsd_part, fsd_lbn);
        err = ESP_ERR_INVALID_RESPONSE;
    }
    if (err != ESP_OK) {
        goto out;
    }
    uint32_t root_lbn = le32(fs->sector + 404);
    uint16_t root_part = le16(fs->sector + 408);
    err = udf_read_node(fs, root_part, root_lbn, &fs->root);
    if (err == ESP_OK && !fs->root.is_dir) {
        fs_node_free(&fs->root);
        err = ESP_ERR_INVALID_RESPONSE;
    }
    if (err != ESP_OK) {
        goto out;
    }

    dstring(lvd + 84, 128, fs->info.volume_label, sizeof(fs->info.volume_label));
    if (!fs->info.volume_label[0]) {
        strlcpy(fs->info.volume_label, v->pvd_label, sizeof(fs->info.volume_label));
    }
    fs->info.type = ATAPI_FS_UDF;

out:
    free(v);
    return err;
}

void udf_unmount(atapi_fs_handle_t fs)
{
    for (int i = 0; i < fs->n_part; i++) {
        free(fs->part[i].meta);
    }
    memset(fs->part, 0, sizeof(fs->part));
    fs->n_part = 0;
}
