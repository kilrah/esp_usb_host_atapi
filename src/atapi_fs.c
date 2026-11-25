/*
 * Read-only file system access: mount, path lookup, directory listings, file reads.
 * The on-disc formats are in atapi_fs_iso9660.c and atapi_fs_udf.c.
 *
 * SPDX-FileCopyrightText: 2026 Andre Bernet
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <inttypes.h>
#include <sys/param.h>
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "atapi_fs_private.h"

static const char *TAG = "atapi_fs";

#define FS_MAX_DEPTH 32

/* ------------------------------------------------------------------------ */
/* Helpers                                                                  */
/* ------------------------------------------------------------------------ */

/* Listings and buffers go to PSRAM when there is some: internal RAM is scarce on the S3 */
void *fs_malloc(size_t size)
{
    return heap_caps_malloc_prefer(size, 2, MALLOC_CAP_SPIRAM, MALLOC_CAP_8BIT);
}

void *fs_realloc(void *ptr, size_t size)
{
    return heap_caps_realloc_prefer(ptr, size, 2, MALLOC_CAP_SPIRAM, MALLOC_CAP_8BIT);
}

static void *fs_calloc(size_t size)
{
    void *p = fs_malloc(size);
    if (p) {
        memset(p, 0, size);
    }
    return p;
}

esp_err_t fs_read_sectors(atapi_fs_handle_t fs, uint32_t lba, uint32_t count, void *buf)
{
    esp_err_t err = atapi_host_read_data(fs->dev, lba, count, buf);
    if (err != ESP_OK) {
        ESP_LOGD(TAG, "read LBA %"PRIu32"+%"PRIu32": %s", lba, count, esp_err_to_name(err));
    }
    return err;
}

/** Append @p cp as UTF-8 at out[pos], if it fits (keeping room for the terminator). Returns the new position */
size_t fs_utf8_put(char *out, size_t cap, size_t pos, uint32_t cp)
{
    char b[4];
    size_t n;
    if (cp < 0x80) {
        b[0] = cp;
        n = 1;
    } else if (cp < 0x800) {
        b[0] = 0xC0 | (cp >> 6);
        b[1] = 0x80 | (cp & 0x3F);
        n = 2;
    } else if (cp < 0x10000) {
        b[0] = 0xE0 | (cp >> 12);
        b[1] = 0x80 | ((cp >> 6) & 0x3F);
        b[2] = 0x80 | (cp & 0x3F);
        n = 3;
    } else {
        b[0] = 0xF0 | (cp >> 18);
        b[1] = 0x80 | ((cp >> 12) & 0x3F);
        b[2] = 0x80 | ((cp >> 6) & 0x3F);
        b[3] = 0x80 | (cp & 0x3F);
        n = 4;
    }
    if (pos + n + 1 > cap) {
        return pos; /* truncate at a character boundary */
    }
    memcpy(out + pos, b, n);
    out[pos + n] = '\0';
    return pos + n;
}

/** Days since 1970-01-01 (proleptic Gregorian) */
int64_t fs_days_from_civil(int y, unsigned m, unsigned d)
{
    y -= m <= 2;
    const int era = (y >= 0 ? y : y - 399) / 400;
    const unsigned yoe = (unsigned)(y - era * 400);
    const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return (int64_t)era * 146097 + (int64_t)doe - 719468;
}

esp_err_t fs_node_add_extent(fs_node_t *node, uint32_t lba, uint32_t len, bool zero)
{
    if (len == 0) {
        return ESP_OK;
    }
    fs_extent_t *last = node->n_ext ? &node->ext[node->n_ext - 1] : NULL;
    if (last && !zero && !last->zero && last->len % FS_SECTOR == 0 &&
        last->lba + last->len / FS_SECTOR == lba && (uint64_t)last->len + len <= UINT32_MAX) {
        last->len += len; /* contiguous: merge */
        return ESP_OK;
    }
    if (last && zero && last->zero && (uint64_t)last->len + len <= UINT32_MAX) {
        last->len += len;
        return ESP_OK;
    }
    fs_extent_t *e = fs_realloc(node->ext, (node->n_ext + 1) * sizeof(*e));
    if (!e) {
        return ESP_ERR_NO_MEM;
    }
    node->ext = e;
    node->ext[node->n_ext++] = (fs_extent_t) {.lba = lba, .len = len, .zero = zero};
    return ESP_OK;
}

void fs_node_free(fs_node_t *node)
{
    free(node->ext);
    free(node->inline_data);
    memset(node, 0, sizeof(*node));
}

static esp_err_t node_copy(fs_node_t *dst, const fs_node_t *src)
{
    *dst = *src;
    dst->ext = NULL;
    dst->inline_data = NULL;
    if (src->n_ext) {
        dst->ext = fs_malloc(src->n_ext * sizeof(fs_extent_t));
        if (!dst->ext) {
            return ESP_ERR_NO_MEM;
        }
        memcpy(dst->ext, src->ext, src->n_ext * sizeof(fs_extent_t));
    }
    if (src->inline_data) {
        dst->inline_data = fs_malloc(src->size ? src->size : 1);
        if (!dst->inline_data) {
            free(dst->ext);
            return ESP_ERR_NO_MEM;
        }
        memcpy(dst->inline_data, src->inline_data, src->size);
    }
    return ESP_OK;
}

/* ------------------------------------------------------------------------ */
/* Directory listings                                                       */
/* ------------------------------------------------------------------------ */

static bool grow(void **p, uint32_t *cap, uint32_t need, size_t elem)
{
    if (need <= *cap) {
        return true;
    }
    uint32_t n = *cap ? *cap * 2 : 16;
    while (n < need) {
        n *= 2;
    }
    void *q = fs_realloc(*p, (size_t)n * elem);
    if (!q) {
        return false;
    }
    *p = q;
    *cap = n;
    return true;
}

esp_err_t fs_list_add(fs_list_t *list, const char *name, size_t name_len, const fs_entry_t *e,
                      const fs_extent_t *ext, uint32_t n_ext)
{
    if (!grow((void **)&list->ent, &list->cap, list->n + 1, sizeof(fs_entry_t)) ||
        !grow((void **)&list->names, &list->names_cap, list->names_len + name_len + 1, 1) ||
        !grow((void **)&list->ext, &list->ext_cap, list->n_ext + n_ext, sizeof(fs_extent_t))) {
        return ESP_ERR_NO_MEM;
    }
    fs_entry_t *d = &list->ent[list->n++];
    *d = *e;
    d->name_off = list->names_len;
    memcpy(list->names + list->names_len, name, name_len);
    list->names[list->names_len + name_len] = '\0';
    list->names_len += name_len + 1;
    d->ext_first = list->n_ext;
    d->n_ext = n_ext;
    if (n_ext) {
        memcpy(list->ext + list->n_ext, ext, n_ext * sizeof(fs_extent_t));
        list->n_ext += n_ext;
    }
    return ESP_OK;
}

static void list_free(fs_list_t *list)
{
    free(list->ent);
    free(list->names);
    free(list->ext);
    memset(list, 0, sizeof(*list));
}

static esp_err_t list_copy(fs_list_t *dst, const fs_list_t *src)
{
    memset(dst, 0, sizeof(*dst));
    dst->key = src->key;
    dst->ent = fs_malloc(MAX(src->n, 1) * sizeof(fs_entry_t));
    dst->names = fs_malloc(MAX(src->names_len, 1));
    dst->ext = fs_malloc(MAX(src->n_ext, 1) * sizeof(fs_extent_t));
    if (!dst->ent || !dst->names || !dst->ext) {
        list_free(dst);
        return ESP_ERR_NO_MEM;
    }
    memcpy(dst->ent, src->ent, src->n * sizeof(fs_entry_t));
    memcpy(dst->names, src->names, src->names_len);
    memcpy(dst->ext, src->ext, src->n_ext * sizeof(fs_extent_t));
    dst->n = dst->cap = src->n;
    dst->names_len = dst->names_cap = src->names_len;
    dst->n_ext = dst->ext_cap = src->n_ext;
    return ESP_OK;
}

/** Read a whole (small) file into a new buffer: directories */
static esp_err_t node_read_all(atapi_fs_handle_t fs, const fs_node_t *node, uint8_t **out, size_t *out_len)
{
    ESP_RETURN_ON_FALSE(node->size <= FS_MAX_DIR_BYTES, ESP_ERR_INVALID_SIZE, TAG, "directory too large");
    size_t len = node->size;
    /* whole sectors, since extents are read sector by sector */
    uint8_t *buf = fs_malloc(MAX(len, 1) + FS_SECTOR);
    if (!buf) {
        return ESP_ERR_NO_MEM;
    }
    if (node->inline_data) {
        memcpy(buf, node->inline_data, len);
    } else {
        size_t pos = 0;
        for (uint32_t i = 0; i < node->n_ext && pos < len; i++) {
            const fs_extent_t *e = &node->ext[i];
            size_t n = MIN((size_t)e->len, len - pos);
            if (e->zero) {
                memset(buf + pos, 0, n);
            } else {
                esp_err_t err = fs_read_sectors(fs, e->lba, (n + FS_SECTOR - 1) / FS_SECTOR, buf + pos);
                if (err != ESP_OK) {
                    free(buf);
                    return err;
                }
            }
            pos += n;
        }
        if (pos < len) {
            len = pos; /* extents shorter than the size: use what there is */
        }
    }
    *out = buf;
    *out_len = len;
    return ESP_OK;
}

/** Listing of directory @p node, from the cache or read now. The pointer is valid while fs->lock is held. */
static esp_err_t list_dir(atapi_fs_handle_t fs, const fs_node_t *node, fs_list_t **out)
{
    fs_list_t *slot = &fs->cache[0];
    for (int i = 0; i < FS_DIR_CACHE; i++) {
        fs_list_t *c = &fs->cache[i];
        if (c->key && c->key == node->key) {
            c->used = ++fs->cache_clock;
            *out = c;
            return ESP_OK;
        }
        if (!c->key || c->used < slot->used) {
            slot = c; /* free slot, or the least recently used */
        }
    }

    uint8_t *data;
    size_t len;
    esp_err_t err = node_read_all(fs, node, &data, &len);
    if (err != ESP_OK) {
        return err;
    }
    fs_list_t list = {0};
    err = fs->info.type == ATAPI_FS_UDF ? udf_parse_dir(fs, data, len, &list) : iso_parse_dir(fs, data, len, &list);
    free(data);
    if (err != ESP_OK) {
        list_free(&list);
        return err;
    }
    list_free(slot);
    *slot = list;
    slot->key = node->key;
    slot->used = ++fs->cache_clock;
    *out = slot;
    return ESP_OK;
}

/** Complete entry @p e (UDF: read its file entry), for stat/readdir */
static esp_err_t entry_resolve(atapi_fs_handle_t fs, fs_list_t *list, fs_entry_t *e)
{
    if (e->resolved) {
        return ESP_OK;
    }
    fs_node_t n = {0};
    esp_err_t err = udf_read_node(fs, e->partref, e->icb_lbn, &n);
    if (err == ESP_OK) {
        e->size = n.size;
        e->mtime = n.mtime;
        e->resolved = true;
    }
    fs_node_free(&n);
    return err;
}

/** Node of entry @p e */
static esp_err_t entry_to_node(atapi_fs_handle_t fs, const fs_list_t *list, const fs_entry_t *e, fs_node_t *node)
{
    memset(node, 0, sizeof(*node));
    if (fs->info.type == ATAPI_FS_UDF) {
        esp_err_t err = udf_read_node(fs, e->partref, e->icb_lbn, node);
        if (err == ESP_OK) {
            node->is_dir = e->is_dir; /* the FID is authoritative for the type */
        }
        return err;
    }
    node->is_dir = e->is_dir;
    node->size = e->size;
    node->mtime = e->mtime;
    for (uint32_t i = 0; i < e->n_ext; i++) {
        const fs_extent_t *x = &list->ext[e->ext_first + i];
        esp_err_t err = fs_node_add_extent(node, x->lba, x->len, x->zero);
        if (err != ESP_OK) {
            fs_node_free(node);
            return err;
        }
    }
    node->key = e->n_ext ? list->ext[e->ext_first].lba + 1 : 0;
    return ESP_OK;
}

static void entry_to_stat(const fs_list_t *list, const fs_entry_t *e, atapi_fs_stat_t *st)
{
    memset(st, 0, sizeof(*st));
    strlcpy(st->name, list->names + e->name_off, sizeof(st->name));
    st->is_dir = e->is_dir;
    st->size = e->size;
    st->mtime = e->mtime;
}

/* ------------------------------------------------------------------------ */
/* Path lookup                                                              */
/* ------------------------------------------------------------------------ */

typedef struct {
    const char *s;
    size_t len;
} comp_t;

static int split_path(const char *path, comp_t *comp)
{
    int n = 0;
    while (*path) {
        while (*path == '/') {
            path++;
        }
        const char *s = path;
        while (*path && *path != '/') {
            path++;
        }
        size_t len = path - s;
        if (len == 0 || (len == 1 && s[0] == '.')) {
            continue;
        }
        if (len == 2 && s[0] == '.' && s[1] == '.') {
            n = n ? n - 1 : 0;
            continue;
        }
        if (n == FS_MAX_DEPTH) {
            return -1;
        }
        comp[n++] = (comp_t) {s, len};
    }
    return n;
}

static fs_entry_t *list_find(fs_list_t *list, const comp_t *c)
{
    for (uint32_t i = 0; i < list->n; i++) {
        const char *name = list->names + list->ent[i].name_off;
        if (strncasecmp(name, c->s, c->len) == 0 && name[c->len] == '\0') {
            return &list->ent[i];
        }
    }
    return NULL;
}

/**
 * Resolve @p path (fs->lock held). @p node gets the target (free with fs_node_free). If @p st is given, it gets
 * the target's directory entry (the root gets name "/").
 */
static esp_err_t lookup(atapi_fs_handle_t fs, const char *path, fs_node_t *node, atapi_fs_stat_t *st)
{
    comp_t comp[FS_MAX_DEPTH];
    int n = split_path(path, comp);
    ESP_RETURN_ON_FALSE(n >= 0, ESP_ERR_INVALID_ARG, TAG, "path too deep");

    fs_node_t cur;
    esp_err_t err = node_copy(&cur, &fs->root);
    if (err != ESP_OK) {
        return err;
    }
    if (n == 0 && st) {
        memset(st, 0, sizeof(*st));
        strcpy(st->name, "/");
        st->is_dir = true;
        st->size = cur.size;
        st->mtime = cur.mtime;
    }
    for (int i = 0; i < n; i++) {
        if (!cur.is_dir) {
            err = ESP_ERR_NOT_FOUND;
            break;
        }
        fs_list_t *list;
        err = list_dir(fs, &cur, &list);
        if (err != ESP_OK) {
            break;
        }
        fs_entry_t *e = list_find(list, &comp[i]);
        if (!e) {
            err = ESP_ERR_NOT_FOUND;
            break;
        }
        fs_node_t next;
        err = entry_to_node(fs, list, e, &next);
        if (err != ESP_OK) {
            break;
        }
        if (st && i == n - 1) {
            e->size = next.size; /* resolved now anyway */
            e->mtime = next.mtime;
            e->resolved = true;
            entry_to_stat(list, e, st);
        }
        fs_node_free(&cur);
        cur = next;
    }
    if (err != ESP_OK) {
        fs_node_free(&cur);
        return err;
    }
    *node = cur;
    return ESP_OK;
}

/* ------------------------------------------------------------------------ */
/* Mount                                                                    */
/* ------------------------------------------------------------------------ */

esp_err_t atapi_fs_mount(atapi_host_device_handle_t dev, const atapi_fs_config_t *config, atapi_fs_handle_t *out)
{
    ESP_RETURN_ON_FALSE(dev && out, ESP_ERR_INVALID_ARG, TAG, "");
    const atapi_fs_config_t def = ATAPI_FS_CONFIG_DEFAULT();
    if (!config) {
        config = &def;
    }

    uint32_t session = config->session_lba;
    uint32_t last_lba = 0;
    atapi_toc_t *toc = fs_malloc(sizeof(*toc));
    if (!toc) {
        return ESP_ERR_NO_MEM;
    }
    esp_err_t err = atapi_host_read_toc(dev, toc);
    if (err == ESP_OK) {
        last_lba = toc->leadout_lba ? toc->leadout_lba - 1 : 0;
        int data = -1;
        for (int i = 0; i < toc->num_tracks; i++) {
            if (atapi_toc_entry_is_data(&toc->tracks[i])) {
                data = i;
            }
        }
        if (session == ATAPI_FS_SESSION_AUTO) {
            if (data < 0) {
                free(toc);
                ESP_LOGD(TAG, "No data track");
                return ESP_ERR_NOT_FOUND;
            }
            session = toc->tracks[data].lba;
        }
    } else if (session == ATAPI_FS_SESSION_AUTO) {
        ESP_LOGW(TAG, "READ TOC failed (%s), looking for a file system at LBA 0", esp_err_to_name(err));
        session = 0;
    }
    free(toc);

    atapi_fs_handle_t fs = fs_calloc(sizeof(*fs));
    if (!fs) {
        return ESP_ERR_NO_MEM;
    }
    fs->dev = dev;
    fs->lock = xSemaphoreCreateMutex();
    fs->sector = fs_malloc(FS_SECTOR);
    if (!fs->lock || !fs->sector) {
        err = ESP_ERR_NO_MEM;
        goto fail;
    }
    fs->info.session_lba = session;

    err = ESP_ERR_NOT_FOUND;
    if (config->type == ATAPI_FS_AUTO || config->type == ATAPI_FS_UDF) {
        err = udf_mount(fs, session, last_lba);
        if (err != ESP_OK) {
            ESP_LOGD(TAG, "No usable UDF: %s", esp_err_to_name(err));
            udf_unmount(fs);
            fs_node_free(&fs->root);
        }
    }
    if (err != ESP_OK && config->type != ATAPI_FS_UDF) {
        esp_err_t e2 = iso_mount(fs, session);
        if (e2 == ESP_OK || err == ESP_ERR_NOT_FOUND) {
            err = e2; /* keep UDF's error if both failed and UDF was there */
        }
    }
    if (err != ESP_OK) {
        goto fail;
    }
    static const char *const names[] = {"auto", "ISO 9660", "ISO 9660 + Joliet", "ISO 9660 + Rock Ridge", "UDF"};
    ESP_LOGI(TAG, "Mounted %s volume \"%s\" (session at LBA %"PRIu32")", names[fs->info.type], fs->info.volume_label,
             session);
    *out = fs;
    return ESP_OK;

fail:
    udf_unmount(fs);
    fs_node_free(&fs->root);
    if (fs->lock) {
        vSemaphoreDelete(fs->lock);
    }
    free(fs->sector);
    free(fs);
    return err;
}

esp_err_t atapi_fs_unmount(atapi_fs_handle_t fs)
{
    ESP_RETURN_ON_FALSE(fs, ESP_ERR_INVALID_ARG, TAG, "");
    if (fs->vfs) {
        atapi_fs_vfs_unregister(fs);
    }
    xSemaphoreTake(fs->lock, portMAX_DELAY);
    int open = fs->open_handles;
    xSemaphoreGive(fs->lock);
    ESP_RETURN_ON_FALSE(open == 0, ESP_ERR_INVALID_STATE, TAG, "%d files/directories still open", open);

    for (int i = 0; i < FS_DIR_CACHE; i++) {
        list_free(&fs->cache[i]);
    }
    udf_unmount(fs);
    fs_node_free(&fs->root);
    vSemaphoreDelete(fs->lock);
    free(fs->sector);
    free(fs);
    return ESP_OK;
}

esp_err_t atapi_fs_get_info(atapi_fs_handle_t fs, atapi_fs_info_t *info)
{
    ESP_RETURN_ON_FALSE(fs && info, ESP_ERR_INVALID_ARG, TAG, "");
    *info = fs->info;
    return ESP_OK;
}

/* ------------------------------------------------------------------------ */
/* Files                                                                    */
/* ------------------------------------------------------------------------ */

esp_err_t atapi_fs_stat(atapi_fs_handle_t fs, const char *path, atapi_fs_stat_t *st)
{
    ESP_RETURN_ON_FALSE(fs && path && st, ESP_ERR_INVALID_ARG, TAG, "");
    xSemaphoreTake(fs->lock, portMAX_DELAY);
    fs_node_t node;
    esp_err_t err = lookup(fs, path, &node, st);
    if (err == ESP_OK) {
        fs_node_free(&node);
    }
    xSemaphoreGive(fs->lock);
    return err;
}

esp_err_t atapi_fs_open(atapi_fs_handle_t fs, const char *path, atapi_fs_file_t **out)
{
    ESP_RETURN_ON_FALSE(fs && path && out, ESP_ERR_INVALID_ARG, TAG, "");
    atapi_fs_file_t *f = fs_calloc(sizeof(*f));
    if (!f) {
        return ESP_ERR_NO_MEM;
    }
    xSemaphoreTake(fs->lock, portMAX_DELAY);
    esp_err_t err = lookup(fs, path, &f->node, NULL);
    if (err == ESP_OK && f->node.is_dir) {
        fs_node_free(&f->node);
        err = ESP_ERR_INVALID_ARG;
    }
    if (err == ESP_OK) {
        fs->open_handles++;
    }
    xSemaphoreGive(fs->lock);
    if (err != ESP_OK) {
        free(f);
        return err;
    }
    f->fs = fs;
    f->bounce_lba = UINT32_MAX;
    *out = f;
    return ESP_OK;
}

void atapi_fs_close(atapi_fs_file_t *f)
{
    if (!f) {
        return;
    }
    xSemaphoreTake(f->fs->lock, portMAX_DELAY);
    f->fs->open_handles--;
    xSemaphoreGive(f->fs->lock);
    fs_node_free(&f->node);
    free(f->bounce);
    free(f);
}

/** Move the extent cursor to the extent containing @p pos. false if the extents end before it */
static bool find_extent(const fs_node_t *n, uint64_t pos, uint32_t *idx, uint64_t *start)
{
    if (pos < *start) {
        *idx = 0;
        *start = 0;
    }
    while (*idx < n->n_ext && pos >= *start + n->ext[*idx].len) {
        *start += n->ext[*idx].len;
        (*idx)++;
    }
    return *idx < n->n_ext;
}

esp_err_t atapi_fs_read(atapi_fs_file_t *f, void *buf, size_t len, size_t *bytes_read)
{
    ESP_RETURN_ON_FALSE(f && (buf || !len), ESP_ERR_INVALID_ARG, TAG, "");
    const fs_node_t *n = &f->node;
    uint8_t *dst = buf;
    size_t done = 0;
    esp_err_t err = ESP_OK;
    if (f->pos < n->size) {
        len = MIN((uint64_t)len, n->size - f->pos);
    } else {
        len = 0;
    }

    if (n->inline_data) {
        memcpy(dst, n->inline_data + f->pos, len);
        done = len;
        f->pos += len;
        len = 0;
    }
    while (done < len) {
        if (!find_extent(n, f->pos, &f->cur_ext, &f->cur_ext_start)) {
            ESP_LOGW(TAG, "File extents end at %"PRIu64" of %"PRIu64" bytes", f->pos, n->size);
            err = ESP_ERR_INVALID_SIZE;
            break;
        }
        const fs_extent_t *e = &n->ext[f->cur_ext];
        uint32_t off = f->pos - f->cur_ext_start;
        size_t chunk = MIN(len - done, (size_t)(e->len - off));
        if (e->zero) {
            memset(dst + done, 0, chunk);
        } else {
            uint32_t lba = e->lba + off / FS_SECTOR;
            uint32_t in_sector = off % FS_SECTOR;
            if (in_sector == 0 && chunk >= FS_SECTOR) {
                /* whole sectors straight into the caller's buffer */
                chunk -= chunk % FS_SECTOR;
                err = fs_read_sectors(f->fs, lba, chunk / FS_SECTOR, dst + done);
            } else {
                if (!f->bounce) {
                    f->bounce = fs_malloc(FS_SECTOR);
                    if (!f->bounce) {
                        err = ESP_ERR_NO_MEM;
                        break;
                    }
                }
                if (f->bounce_lba != lba) {
                    f->bounce_lba = UINT32_MAX;
                    err = fs_read_sectors(f->fs, lba, 1, f->bounce);
                    if (err == ESP_OK) {
                        f->bounce_lba = lba;
                    }
                }
                chunk = MIN(chunk, (size_t)(FS_SECTOR - in_sector));
                if (err == ESP_OK) {
                    memcpy(dst + done, f->bounce + in_sector, chunk);
                }
            }
            if (err != ESP_OK) {
                break;
            }
        }
        done += chunk;
        f->pos += chunk;
    }
    if (bytes_read) {
        *bytes_read = done;
    }
    return err;
}

esp_err_t atapi_fs_seek(atapi_fs_file_t *f, uint64_t pos)
{
    ESP_RETURN_ON_FALSE(f && pos <= f->node.size, ESP_ERR_INVALID_ARG, TAG, "");
    f->pos = pos;
    return ESP_OK;
}

uint64_t atapi_fs_tell(const atapi_fs_file_t *f)
{
    return f ? f->pos : 0;
}

uint64_t atapi_fs_size(const atapi_fs_file_t *f)
{
    return f ? f->node.size : 0;
}

esp_err_t atapi_fs_map(const atapi_fs_file_t *f, uint64_t offset, uint32_t *lba, uint64_t *run_bytes)
{
    ESP_RETURN_ON_FALSE(f && lba && offset < f->node.size, ESP_ERR_INVALID_ARG, TAG, "");
    const fs_node_t *n = &f->node;
    if (n->inline_data) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    uint32_t idx = 0;
    uint64_t start = 0;
    if (!find_extent(n, offset, &idx, &start) || n->ext[idx].zero) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    const fs_extent_t *e = &n->ext[idx];
    uint32_t sector_off = (offset - start) / FS_SECTOR * FS_SECTOR;
    *lba = e->lba + sector_off / FS_SECTOR;
    if (run_bytes) {
        uint64_t run = e->len - sector_off;
        /* following extents that continue on the disc (e.g. ISO 9660 multi-extent files) */
        uint32_t next_lba = e->lba + e->len / FS_SECTOR;
        for (uint32_t i = idx + 1; i < n->n_ext && n->ext[i - 1].len % FS_SECTOR == 0 &&
                !n->ext[i].zero && n->ext[i].lba == next_lba; i++) {
            run += n->ext[i].len;
            next_lba += n->ext[i].len / FS_SECTOR;
        }
        *run_bytes = MIN(run, n->size - (start + sector_off)); /* start + sector_off: file offset of *lba */
    }
    return ESP_OK;
}

/* ------------------------------------------------------------------------ */
/* Directories                                                              */
/* ------------------------------------------------------------------------ */

esp_err_t atapi_fs_opendir(atapi_fs_handle_t fs, const char *path, atapi_fs_dir_t **out)
{
    ESP_RETURN_ON_FALSE(fs && path && out, ESP_ERR_INVALID_ARG, TAG, "");
    atapi_fs_dir_t *d = fs_calloc(sizeof(*d));
    if (!d) {
        return ESP_ERR_NO_MEM;
    }
    xSemaphoreTake(fs->lock, portMAX_DELAY);
    fs_node_t node;
    esp_err_t err = lookup(fs, path, &node, NULL);
    if (err == ESP_OK) {
        if (node.is_dir) {
            fs_list_t *list;
            err = list_dir(fs, &node, &list);
            if (err == ESP_OK) {
                err = list_copy(&d->list, list); /* the cached one may be evicted */
            }
        } else {
            err = ESP_ERR_INVALID_ARG;
        }
        fs_node_free(&node);
    }
    if (err == ESP_OK) {
        fs->open_handles++;
    }
    xSemaphoreGive(fs->lock);
    if (err != ESP_OK) {
        free(d);
        return err;
    }
    d->fs = fs;
    *out = d;
    return ESP_OK;
}

esp_err_t atapi_fs_readdir(atapi_fs_dir_t *d, atapi_fs_stat_t *entry)
{
    ESP_RETURN_ON_FALSE(d && entry, ESP_ERR_INVALID_ARG, TAG, "");
    if (d->idx >= d->list.n) {
        return ESP_ERR_NOT_FOUND;
    }
    fs_entry_t *e = &d->list.ent[d->idx];
    if (!e->resolved) {
        xSemaphoreTake(d->fs->lock, portMAX_DELAY);
        esp_err_t err = entry_resolve(d->fs, &d->list, e);
        xSemaphoreGive(d->fs->lock);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Can't read the file entry of %s: %s", d->list.names + e->name_off, esp_err_to_name(err));
            /* still list it, without size */
        }
    }
    entry_to_stat(&d->list, e, entry);
    d->idx++;
    return ESP_OK;
}

/** Name and type of the next entry without reading its file entry (VFS readdir) */
esp_err_t atapi_fs_readdir_fast(atapi_fs_dir_t *d, const char **name, bool *is_dir, long *index)
{
    if (d->idx >= d->list.n) {
        return ESP_ERR_NOT_FOUND;
    }
    const fs_entry_t *e = &d->list.ent[d->idx];
    *name = d->list.names + e->name_off;
    *is_dir = e->is_dir;
    *index = d->idx++;
    return ESP_OK;
}

long atapi_fs_telldir(atapi_fs_dir_t *d)
{
    return d->idx;
}

void atapi_fs_seekdir(atapi_fs_dir_t *d, long idx)
{
    d->idx = idx < 0 ? 0 : MIN((uint32_t)idx, d->list.n);
}

void atapi_fs_rewinddir(atapi_fs_dir_t *d)
{
    if (d) {
        d->idx = 0;
    }
}

void atapi_fs_closedir(atapi_fs_dir_t *d)
{
    if (!d) {
        return;
    }
    xSemaphoreTake(d->fs->lock, portMAX_DELAY);
    d->fs->open_handles--;
    xSemaphoreGive(d->fs->lock);
    list_free(&d->list);
    free(d);
}
