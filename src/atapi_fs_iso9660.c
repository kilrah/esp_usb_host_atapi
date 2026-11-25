/*
 * ISO 9660 (ECMA-119) with Joliet and Rock Ridge (SUSP/RRIP) names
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

#define VD_FIRST       16  /* volume descriptors start at sector 16 of the session */
#define VD_MAX         64
#define VD_PRIMARY     1
#define VD_SUPPLEMENT  2
#define VD_TERMINATOR  255

#define DR_MIN_LEN     34
#define DR_FLAG_HIDDEN 0x01
#define DR_FLAG_DIR    0x02
#define DR_FLAG_ASSOC  0x04
#define DR_FLAG_MULTI  0x80 /* not the final record of a multi-extent file */

#define NAME_MAX_UTF8  768

static inline uint32_t le32(const uint8_t *p)
{
    return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline uint16_t le16(const uint8_t *p)
{
    return p[0] | (p[1] << 8);
}

/** Recording date of a directory record (7 bytes) */
static int64_t dr_time(const uint8_t *t)
{
    if (t[1] < 1 || t[1] > 12 || t[2] < 1 || t[2] > 31) {
        return 0;
    }
    int64_t s = fs_days_from_civil(1900 + t[0], t[1], t[2]) * 86400 + t[3] * 3600 + t[4] * 60 + t[5];
    return s - (int8_t)t[6] * 15 * 60; /* offset from GMT in 15 min units */
}

static bool valid_utf8(const uint8_t *s, size_t n)
{
    for (size_t i = 0; i < n;) {
        uint8_t c = s[i];
        size_t k = c < 0x80 ? 1 : (c & 0xE0) == 0xC0 ? 2 : (c & 0xF0) == 0xE0 ? 3 : (c & 0xF8) == 0xF0 ? 4 : 0;
        if (!k || i + k > n) {
            return false;
        }
        for (size_t j = 1; j < k; j++) {
            if ((s[i + j] & 0xC0) != 0x80) {
                return false;
            }
        }
        i += k;
    }
    return true;
}

/** 8-bit name: UTF-8 as is (Rock Ridge from Linux), otherwise Latin-1 */
static size_t name_8bit(const uint8_t *s, size_t n, char *out, size_t cap)
{
    size_t pos = 0;
    out[0] = '\0';
    if (valid_utf8(s, n)) {
        pos = MIN(n, cap - 1);
        while (pos > 0 && pos < n && (s[pos] & 0xC0) == 0x80) {
            pos--; /* truncate at a character boundary */
        }
        memcpy(out, s, pos);
        out[pos] = '\0';
        return pos;
    }
    for (size_t i = 0; i < n; i++) {
        pos = fs_utf8_put(out, cap, pos, s[i]);
    }
    return pos;
}

/** Joliet: UCS-2 big endian (UTF-16 surrogate pairs accepted) */
static size_t name_ucs2(const uint8_t *s, size_t n, char *out, size_t cap)
{
    size_t pos = 0;
    out[0] = '\0';
    for (size_t i = 0; i + 1 < n; i += 2) {
        uint32_t cp = (s[i] << 8) | s[i + 1];
        if (cp >= 0xD800 && cp < 0xDC00 && i + 3 < n) {
            uint32_t lo = (s[i + 2] << 8) | s[i + 3];
            if (lo >= 0xDC00 && lo < 0xE000) {
                cp = 0x10000 + ((cp - 0xD800) << 10) + (lo - 0xDC00);
                i += 2;
            }
        }
        pos = fs_utf8_put(out, cap, pos, cp);
    }
    return pos;
}

/** Remove the ";1" version and the trailing '.' of a name without extension */
static size_t strip_version(char *name, size_t len)
{
    char *semi = memchr(name, ';', len);
    if (semi) {
        len = semi - name;
    }
    if (len > 1 && name[len - 1] == '.') {
        len--;
    }
    name[len] = '\0';
    return len;
}

/**
 * Walk the SUSP entries of a system use area. Returns the Rock Ridge name (NM entries, concatenated) in @p out, and
 * flags for RE (relocated directory, hidden in the tree).
 */
static bool susp_scan(const uint8_t *sua, size_t len, char *out, size_t cap, size_t *out_len, bool *relocated,
                      bool *any_rr)
{
    uint8_t nm[256 * 2];
    size_t nm_len = 0;
    bool have_nm = false;
    for (size_t p = 0; p + 4 <= len;) {
        const uint8_t *e = sua + p;
        uint8_t elen = e[2];
        if (elen < 4 || p + elen > len) {
            break;
        }
        if (e[0] == 'N' && e[1] == 'M' && elen >= 5) {
            uint8_t flags = e[4];
            if (!(flags & 0x06)) { /* not "." or ".." */
                size_t n = MIN((size_t)(elen - 5), sizeof(nm) - nm_len);
                memcpy(nm + nm_len, e + 5, n);
                nm_len += n;
                have_nm = true;
            }
        } else if (e[0] == 'R' && e[1] == 'E') {
            *relocated = true;
        } else if (e[0] == 'S' && e[1] == 'T') {
            break;
        }
        if (any_rr && ((e[0] == 'P' && e[1] == 'X') || (e[0] == 'R' && e[1] == 'R') || (e[0] == 'N' && e[1] == 'M') ||
                       (e[0] == 'E' && e[1] == 'R') || (e[0] == 'T' && e[1] == 'F'))) {
            *any_rr = true;
        }
        p += elen;
    }
    if (have_nm && nm_len) {
        *out_len = name_8bit(nm, nm_len, out, cap);
        return true;
    }
    return false;
}

static const uint8_t *dr_sua(const uint8_t *r, size_t *len)
{
    uint8_t rl = r[0], nl = r[32];
    size_t off = 33 + nl + !(nl & 1); /* padding byte after an even-length name */
    *len = off < rl ? rl - off : 0;
    return r + off;
}

esp_err_t iso_parse_dir(atapi_fs_handle_t fs, const uint8_t *data, size_t len, fs_list_t *list)
{
    char *name = malloc(NAME_MAX_UTF8);
    fs_extent_t *pending = NULL; /* extents of a multi-extent file */
    uint32_t n_pending = 0;
    if (!name) {
        return ESP_ERR_NO_MEM;
    }
    esp_err_t err = ESP_OK;
    for (size_t pos = 0; pos < len;) {
        const uint8_t *r = data + pos;
        uint8_t rl = r[0];
        size_t in_sector = pos % FS_SECTOR;
        if (rl == 0 || in_sector + rl > FS_SECTOR || pos + rl > len) {
            pos += FS_SECTOR - in_sector; /* records don't cross sectors: rest of this one is padding */
            continue;
        }
        pos += rl;
        if (rl < DR_MIN_LEN || 33 + r[32] > rl) {
            continue;
        }
        uint8_t nl = r[32];
        const uint8_t *id = r + 33;
        uint8_t flags = r[25];
        if (nl == 1 && (id[0] == 0 || id[0] == 1)) {
            continue; /* "." and ".." */
        }
        if (flags & DR_FLAG_ASSOC) {
            continue;
        }

        fs_extent_t ext = {.lba = le32(r + 2) + r[1], .len = le32(r + 10)}; /* skip the extended attribute record */
        if (flags & DR_FLAG_MULTI) {
            fs_extent_t *p = realloc(pending, (n_pending + 1) * sizeof(*p));
            if (!p) {
                err = ESP_ERR_NO_MEM;
                break;
            }
            pending = p;
            pending[n_pending++] = ext;
            continue;
        }

        size_t name_len = 0;
        bool relocated = false, have_rr_name = false;
        if (fs->rock_ridge) {
            size_t sl;
            const uint8_t *sua = dr_sua(r, &sl);
            if (sl > fs->susp_skip) {
                have_rr_name = susp_scan(sua + fs->susp_skip, sl - fs->susp_skip, name, NAME_MAX_UTF8, &name_len,
                                         &relocated, NULL);
            }
        }
        if (relocated) {
            n_pending = 0;
            continue; /* shown at its original place through a CL entry (not supported: deep trees > 8 levels) */
        }
        if (!have_rr_name) {
            name_len = fs->joliet ? name_ucs2(id, nl, name, NAME_MAX_UTF8) : name_8bit(id, nl, name, NAME_MAX_UTF8);
            name_len = strip_version(name, name_len);
        }

        fs_entry_t e = {
            .is_dir = (flags & DR_FLAG_DIR) != 0,
            .resolved = true,
            .mtime = dr_time(r + 18),
        };
        fs_extent_t *p = realloc(pending, (n_pending + 1) * sizeof(*p));
        if (!p) {
            err = ESP_ERR_NO_MEM;
            break;
        }
        pending = p;
        pending[n_pending++] = ext;
        for (uint32_t i = 0; i < n_pending; i++) {
            e.size += pending[i].len;
        }
        err = fs_list_add(list, name, name_len, &e, pending, n_pending);
        n_pending = 0;
        if (err != ESP_OK) {
            break;
        }
    }
    free(pending);
    free(name);
    return err;
}

/** Joliet escape sequence of a supplementary volume descriptor: %/@, %/C or %/E (UCS-2 levels 1-3) */
static bool is_joliet(const uint8_t *vd)
{
    const uint8_t *esc = vd + 88;
    return esc[0] == '%' && esc[1] == '/' && (esc[2] == '@' || esc[2] == 'C' || esc[2] == 'E');
}

/** Root node from the root directory record of a volume descriptor */
static esp_err_t root_from_vd(atapi_fs_handle_t fs, const uint8_t *vd)
{
    const uint8_t *r = vd + 156;
    fs_node_t *root = &fs->root;
    memset(root, 0, sizeof(*root));
    root->is_dir = true;
    root->size = le32(r + 10);
    root->mtime = dr_time(r + 18);
    uint32_t lba = le32(r + 2) + r[1];
    root->key = lba + 1;
    return fs_node_add_extent(root, lba, root->size, false);
}

esp_err_t iso_mount(atapi_fs_handle_t fs, uint32_t session)
{
    uint8_t *pvd = fs_malloc(2 * FS_SECTOR);
    if (!pvd) {
        return ESP_ERR_NO_MEM;
    }
    uint8_t *svd = pvd + FS_SECTOR;
    bool have_pvd = false, have_joliet = false;
    esp_err_t err = ESP_OK;

    for (uint32_t i = 0; i < VD_MAX; i++) {
        err = fs_read_sectors(fs, session + VD_FIRST + i, 1, fs->sector);
        if (err != ESP_OK) {
            break;
        }
        const uint8_t *vd = fs->sector;
        if (memcmp(vd + 1, "CD001", 5) != 0) {
            break;
        }
        if (vd[0] == VD_PRIMARY && !have_pvd) {
            memcpy(pvd, vd, FS_SECTOR);
            have_pvd = true;
        } else if (vd[0] == VD_SUPPLEMENT && !have_joliet && is_joliet(vd)) {
            memcpy(svd, vd, FS_SECTOR);
            have_joliet = true;
        } else if (vd[0] == VD_TERMINATOR) {
            break;
        }
    }
    if (!have_pvd) {
        free(pvd);
        return err != ESP_OK ? err : ESP_ERR_NOT_FOUND;
    }
    if (le16(pvd + 128) != FS_SECTOR) {
        ESP_LOGW(TAG, "ISO 9660 logical block size %u not supported", le16(pvd + 128));
        free(pvd);
        return ESP_ERR_NOT_SUPPORTED;
    }

    /* Rock Ridge: the root's "." record starts its system use area with an SP entry (SUSP), followed by RRIP
     * entries. Its skip length applies to all other records. */
    err = root_from_vd(fs, pvd);
    if (err == ESP_OK) {
        err = fs_read_sectors(fs, fs->root.ext[0].lba, 1, fs->sector);
    }
    if (err == ESP_OK) {
        const uint8_t *r = fs->sector;
        size_t sl;
        const uint8_t *sua = dr_sua(r, &sl);
        if (r[0] >= DR_MIN_LEN && sl >= 7 && sua[0] == 'S' && sua[1] == 'P' && sua[4] == 0xBE && sua[5] == 0xEF) {
            fs->susp_skip = sua[6];
            char tmp[8];
            size_t tl;
            bool reloc = false, any_rr = false;
            susp_scan(sua, sl, tmp, sizeof(tmp), &tl, &reloc, &any_rr);
            fs->rock_ridge = any_rr;
        }
    }

    if (err == ESP_OK) {
        const uint8_t *label_vd = pvd;
        if (fs->rock_ridge) {
            fs->info.type = ATAPI_FS_ISO9660_RR;
        } else if (have_joliet) {
            fs_node_free(&fs->root);
            err = root_from_vd(fs, svd);
            fs->joliet = true;
            fs->info.type = ATAPI_FS_ISO9660_JOLIET;
            label_vd = svd;
        } else {
            fs->info.type = ATAPI_FS_ISO9660;
        }
        if (have_joliet) {
            name_ucs2(svd + 40, 32, fs->info.volume_label, sizeof(fs->info.volume_label));
        } else {
            name_8bit(label_vd + 40, 32, fs->info.volume_label, sizeof(fs->info.volume_label));
        }
        size_t l = strlen(fs->info.volume_label);
        while (l && fs->info.volume_label[l - 1] == ' ') {
            fs->info.volume_label[--l] = '\0';
        }
    }
    if (err != ESP_OK) {
        fs_node_free(&fs->root);
    }
    free(pvd);
    return err;
}
