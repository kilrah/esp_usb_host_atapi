/*
 * SPDX-FileCopyrightText: 2026 Andre Bernet
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "usb/atapi_fs.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FS_SECTOR              2048
#define FS_MAX_DIR_BYTES       (8u * 1024 * 1024) /* sanity limit for a directory's size */
#define FS_DIR_CACHE           4                  /* directory listings kept */
#define FS_MAX_PARTITIONS      4

/* One run of sectors. A file's extents are in file order */
typedef struct {
    uint32_t lba;
    uint32_t len;     /* bytes */
    bool zero;        /* not recorded: reads as zeros (UDF) */
} fs_extent_t;

/* A resolved file or directory */
typedef struct {
    bool is_dir;
    uint64_t size;
    int64_t mtime;
    fs_extent_t *ext;
    uint32_t n_ext;
    uint8_t *inline_data; /* UDF: data embedded in the file entry (size bytes) */
    uint32_t key;         /* identity of a directory, for the listing cache */
} fs_node_t;

/* A directory entry in a listing. ISO 9660 entries are complete; UDF entries refer to a file entry (ICB) and
 * are resolved when needed */
typedef struct {
    uint32_t name_off;
    bool is_dir;
    bool resolved;      /* size, mtime and extents are valid */
    uint16_t partref;   /* UDF ICB */
    uint32_t icb_lbn;
    uint64_t size;
    int64_t mtime;
    uint32_t ext_first; /* into list->ext */
    uint32_t n_ext;
} fs_entry_t;

typedef struct {
    uint32_t key;       /* 0: unused */
    uint32_t used;      /* LRU stamp */
    fs_entry_t *ent;
    uint32_t n, cap;
    char *names;
    uint32_t names_len, names_cap;
    fs_extent_t *ext;
    uint32_t n_ext, ext_cap;
} fs_list_t;

typedef enum { UDF_PART_PHYSICAL, UDF_PART_METADATA } udf_part_kind_t;

typedef struct {
    udf_part_kind_t kind;
    uint16_t number;     /* partition number (physical) */
    uint32_t start;      /* physical: first LBA */
    uint32_t length;
    fs_extent_t *meta;   /* metadata partition: extents of the metadata file (absolute LBAs) */
    uint32_t n_meta;
} udf_part_t;

struct atapi_fs {
    atapi_host_device_handle_t dev;
    SemaphoreHandle_t lock;     /* metadata (listing cache, sector buffer) */
    atapi_fs_info_t info;
    fs_node_t root;
    bool joliet;                /* ISO: names are UCS-2 */
    bool rock_ridge;            /* ISO: use Rock Ridge NM names */
    uint8_t susp_skip;          /* ISO: SUSP bytes to skip at the start of the system use area */
    udf_part_t part[FS_MAX_PARTITIONS];
    int n_part;
    fs_list_t cache[FS_DIR_CACHE];
    uint32_t cache_clock;
    uint8_t *sector;            /* FS_SECTOR bytes, protected by lock */
    int open_handles;
    void *vfs;                  /* VFS registration, if any */
};

struct atapi_fs_file {
    atapi_fs_handle_t fs;
    fs_node_t node;
    uint64_t pos;
    uint32_t cur_ext;           /* extent containing pos (cursor) */
    uint64_t cur_ext_start;     /* file offset of extent cur_ext */
    uint8_t *bounce;            /* partial sectors */
    uint32_t bounce_lba;        /* sector in bounce, UINT32_MAX if none */
};

struct atapi_fs_dir {
    atapi_fs_handle_t fs;
    fs_list_t list;             /* private copy */
    uint32_t idx;
};

/* Common helpers (atapi_fs.c) */
void *fs_malloc(size_t size);
void *fs_realloc(void *ptr, size_t size);
esp_err_t fs_read_sectors(atapi_fs_handle_t fs, uint32_t lba, uint32_t count, void *buf);
esp_err_t fs_list_add(fs_list_t *list, const char *name, size_t name_len, const fs_entry_t *e,
                      const fs_extent_t *ext, uint32_t n_ext);
esp_err_t fs_node_add_extent(fs_node_t *node, uint32_t lba, uint32_t len, bool zero);
void fs_node_free(fs_node_t *node);
size_t fs_utf8_put(char *out, size_t cap, size_t pos, uint32_t cp);
int64_t fs_days_from_civil(int y, unsigned m, unsigned d);

/* Directory iteration without reading UDF file entries, for the VFS (atapi_fs.c) */
esp_err_t atapi_fs_readdir_fast(atapi_fs_dir_t *d, const char **name, bool *is_dir, long *index);
long atapi_fs_telldir(atapi_fs_dir_t *d);
void atapi_fs_seekdir(atapi_fs_dir_t *d, long idx);

/* ISO 9660 (atapi_fs_iso9660.c): picks Rock Ridge, else Joliet, else plain names */
esp_err_t iso_mount(atapi_fs_handle_t fs, uint32_t session);
esp_err_t iso_parse_dir(atapi_fs_handle_t fs, const uint8_t *data, size_t len, fs_list_t *list);

/* UDF (atapi_fs_udf.c) */
esp_err_t udf_mount(atapi_fs_handle_t fs, uint32_t session, uint32_t last_lba);
esp_err_t udf_parse_dir(atapi_fs_handle_t fs, const uint8_t *data, size_t len, fs_list_t *list);
esp_err_t udf_read_node(atapi_fs_handle_t fs, uint16_t partref, uint32_t lbn, fs_node_t *node);
void udf_unmount(atapi_fs_handle_t fs);

#ifdef __cplusplus
}
#endif
