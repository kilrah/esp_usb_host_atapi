/*
 * Read-only ISO 9660 (Joliet, Rock Ridge) and UDF file system access for discs in an ATAPI drive
 *
 * SPDX-FileCopyrightText: 2026 Andre Bernet
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "usb/atapi_host.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct atapi_fs *atapi_fs_handle_t;
typedef struct atapi_fs_file atapi_fs_file_t;
typedef struct atapi_fs_dir atapi_fs_dir_t;

/** File system to mount (config) / that was mounted (info) */
typedef enum {
    ATAPI_FS_AUTO = 0,       /*!< Config only: UDF if the disc has it, otherwise ISO 9660 */
    ATAPI_FS_ISO9660,        /*!< Plain ISO 9660 (8.3 upper-case names) */
    ATAPI_FS_ISO9660_JOLIET, /*!< ISO 9660 with Joliet (Unicode) names */
    ATAPI_FS_ISO9660_RR,     /*!< ISO 9660 with Rock Ridge (POSIX) names */
    ATAPI_FS_UDF,            /*!< UDF 1.02 - 2.60 (physical, sparable and metadata partitions) */
} atapi_fs_type_t;

#define ATAPI_FS_SESSION_AUTO UINT32_MAX /*!< Use the start of the last data track in the TOC */

typedef struct {
    atapi_fs_type_t type;  /*!< ATAPI_FS_AUTO, ATAPI_FS_UDF, or any ATAPI_FS_ISO9660* (picks the best ISO flavour) */
    uint32_t session_lba;  /*!< Start of the session holding the file system, or ATAPI_FS_SESSION_AUTO */
} atapi_fs_config_t;

#define ATAPI_FS_CONFIG_DEFAULT() { .type = ATAPI_FS_AUTO, .session_lba = ATAPI_FS_SESSION_AUTO }

typedef struct {
    atapi_fs_type_t type;
    char volume_label[128]; /*!< UTF-8 */
    uint32_t session_lba;   /*!< Start of the session the file system was found in */
} atapi_fs_info_t;

typedef struct {
    char name[256];  /*!< UTF-8, truncated at a character boundary if longer */
    bool is_dir;
    uint64_t size;   /*!< Bytes */
    int64_t mtime;   /*!< Modification time, seconds since 1970 (UTC), 0 if unknown */
} atapi_fs_stat_t;

/**
 * @brief Mount the file system of the disc in the drive.
 *
 * The disc must be ready (atapi_host_wait_ready()). With ATAPI_FS_SESSION_AUTO, the TOC is read and the file system
 * is looked for at the start of the last data track: on a multi-session disc that is the last session, which holds
 * the complete directory tree (ISO 9660) or the anchor (UDF). This also finds the data session of an Enhanced CD.
 *
 * @param config NULL for ATAPI_FS_CONFIG_DEFAULT()
 * @return ESP_OK, ESP_ERR_NOT_FOUND (no data track or no supported file system), ESP_ERR_NOT_SUPPORTED (e.g. UDF
 *         virtual partition of an incrementally written disc), ESP_ERR_NO_MEM, or a drive error
 */
esp_err_t atapi_fs_mount(atapi_host_device_handle_t dev, const atapi_fs_config_t *config, atapi_fs_handle_t *fs);

/**
 * @brief Unmount. Unregisters the VFS mount, if any (closing its files).
 * @return ESP_ERR_INVALID_STATE if files or directories opened through this API are still open
 */
esp_err_t atapi_fs_unmount(atapi_fs_handle_t fs);

esp_err_t atapi_fs_get_info(atapi_fs_handle_t fs, atapi_fs_info_t *info);

/*
 * Paths are absolute within the volume, separated by '/' ("/VIDEO_TS/VIDEO_TS.IFO"). "." and ".." are understood.
 * Names are matched without regard to ASCII case. ISO 9660 version suffixes (";1") are removed from names.
 *
 * The functions are thread safe for different handles. A single file or directory handle must not be used by two
 * tasks at the same time.
 */

esp_err_t atapi_fs_stat(atapi_fs_handle_t fs, const char *path, atapi_fs_stat_t *st);

/** @return ESP_OK, ESP_ERR_NOT_FOUND, ESP_ERR_INVALID_ARG (path is a directory), or a drive error */
esp_err_t atapi_fs_open(atapi_fs_handle_t fs, const char *path, atapi_fs_file_t **file);

/**
 * @brief Read from the current position. Whole sectors are read straight into @p buf, so large aligned reads are
 *        as fast as atapi_host_read_data().
 * @param[out] bytes_read Less than @p len only at the end of the file
 */
esp_err_t atapi_fs_read(atapi_fs_file_t *file, void *buf, size_t len, size_t *bytes_read);

/** @return ESP_ERR_INVALID_ARG if @p pos is beyond the end of the file */
esp_err_t atapi_fs_seek(atapi_fs_file_t *file, uint64_t pos);

uint64_t atapi_fs_tell(const atapi_fs_file_t *file);

uint64_t atapi_fs_size(const atapi_fs_file_t *file);

/**
 * @brief Where the file's data at @p offset is on the disc, for reading it with atapi_host_read_data() directly
 *        (e.g. DVD-Video VOBs, whose navigation data addresses sectors).
 *
 * @param[out] lba        Sector holding the byte at @p offset
 * @param[out] run_bytes  Bytes from the start of that sector that follow contiguously on the disc (up to the end
 *                        of the extent or file)
 * @return ESP_OK, ESP_ERR_INVALID_ARG (offset beyond the end), ESP_ERR_NOT_SUPPORTED (data stored in the file
 *         entry itself, or an unrecorded extent, which reads as zeros)
 */
esp_err_t atapi_fs_map(const atapi_fs_file_t *file, uint64_t offset, uint32_t *lba, uint64_t *run_bytes);

void atapi_fs_close(atapi_fs_file_t *file);

esp_err_t atapi_fs_opendir(atapi_fs_handle_t fs, const char *path, atapi_fs_dir_t **dir);

/** @return ESP_OK, ESP_ERR_NOT_FOUND at the end of the directory, or an error */
esp_err_t atapi_fs_readdir(atapi_fs_dir_t *dir, atapi_fs_stat_t *entry);

void atapi_fs_rewinddir(atapi_fs_dir_t *dir);

void atapi_fs_closedir(atapi_fs_dir_t *dir);

/**
 * @brief Make the volume available through the ESP-IDF VFS (fopen, read, opendir, stat ...) under @p base_path.
 *
 * Read-only. off_t is 32 bits in ESP-IDF, so stat() and lseek() can't express files of 2 GB or more (st_size is
 * clamped); use the direct API for those.
 *
 * @param max_files Maximum number of files open through the VFS at the same time
 */
esp_err_t atapi_fs_vfs_register(atapi_fs_handle_t fs, const char *base_path, int max_files);

/** Unregister the VFS mount (also done by atapi_fs_unmount()). Files still open through it are closed. */
esp_err_t atapi_fs_vfs_unregister(atapi_fs_handle_t fs);

#ifdef __cplusplus
}
#endif
