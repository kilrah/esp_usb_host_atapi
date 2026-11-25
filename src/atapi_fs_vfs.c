/*
 * ESP-IDF VFS binding of the read-only disc file system
 *
 * SPDX-FileCopyrightText: 2026 Andre Bernet
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <dirent.h>
#include <sys/stat.h>
#include <sys/param.h>
#include "esp_check.h"
#include "esp_vfs.h"
#include "esp_vfs_ops.h"
#include "atapi_fs_private.h"

static const char *TAG = "atapi_fs";

typedef struct {
    DIR dir; /* must be first: the VFS layer fills dd_vfs_idx */
    atapi_fs_dir_t *d;
    struct dirent de;
} vfs_dir_t;

typedef struct {
    atapi_fs_handle_t fs;
    char base[ESP_VFS_PATH_MAX + 1];
    SemaphoreHandle_t lock; /* file table */
    int max_files;
    atapi_fs_file_t *files[];
} vfs_ctx_t;

static int err_to_errno(esp_err_t err)
{
    switch (err) {
    case ESP_OK: return 0;
    case ESP_ERR_NOT_FOUND: return ENOENT;
    case ESP_ERR_NO_MEM: return ENOMEM;
    case ESP_ERR_INVALID_ARG: return EINVAL;
#ifdef ENOMEDIUM
    case ESP_ERR_ATAPI_NO_MEDIUM: return ENOMEDIUM;
#endif
    default: return EIO;
    }
}

static atapi_fs_file_t *get_file(vfs_ctx_t *c, int fd)
{
    return (fd >= 0 && fd < c->max_files) ? c->files[fd] : NULL;
}

static int vfs_open(void *ctx, const char *path, int flags, int mode)
{
    vfs_ctx_t *c = ctx;
    if ((flags & O_ACCMODE) != O_RDONLY || (flags & (O_CREAT | O_TRUNC | O_APPEND))) {
        errno = EROFS;
        return -1;
    }
    atapi_fs_file_t *f;
    esp_err_t err = atapi_fs_open(c->fs, path, &f);
    if (err != ESP_OK) {
        errno = err == ESP_ERR_INVALID_ARG ? EISDIR : err_to_errno(err);
        return -1;
    }
    xSemaphoreTake(c->lock, portMAX_DELAY);
    int fd;
    for (fd = 0; fd < c->max_files && c->files[fd]; fd++) {
    }
    if (fd < c->max_files) {
        c->files[fd] = f;
    }
    xSemaphoreGive(c->lock);
    if (fd == c->max_files) {
        atapi_fs_close(f);
        errno = ENFILE;
        return -1;
    }
    return fd;
}

static int vfs_close(void *ctx, int fd)
{
    vfs_ctx_t *c = ctx;
    xSemaphoreTake(c->lock, portMAX_DELAY);
    atapi_fs_file_t *f = get_file(c, fd);
    if (f) {
        c->files[fd] = NULL;
    }
    xSemaphoreGive(c->lock);
    if (!f) {
        errno = EBADF;
        return -1;
    }
    atapi_fs_close(f);
    return 0;
}

static ssize_t vfs_read(void *ctx, int fd, void *dst, size_t size)
{
    atapi_fs_file_t *f = get_file(ctx, fd);
    if (!f) {
        errno = EBADF;
        return -1;
    }
    size_t n = 0;
    esp_err_t err = atapi_fs_read(f, dst, size, &n);
    if (err != ESP_OK && n == 0) {
        errno = err_to_errno(err);
        return -1;
    }
    return n;
}

static ssize_t vfs_pread(void *ctx, int fd, void *dst, size_t size, off_t offset)
{
    atapi_fs_file_t *f = get_file(ctx, fd);
    if (!f) {
        errno = EBADF;
        return -1;
    }
    if (offset < 0) {
        errno = EINVAL;
        return -1;
    }
    uint64_t saved = atapi_fs_tell(f);
    if ((uint64_t)offset >= atapi_fs_size(f)) {
        return 0;
    }
    atapi_fs_seek(f, offset);
    size_t n = 0;
    esp_err_t err = atapi_fs_read(f, dst, size, &n);
    atapi_fs_seek(f, saved);
    if (err != ESP_OK && n == 0) {
        errno = err_to_errno(err);
        return -1;
    }
    return n;
}

static ssize_t vfs_write(void *ctx, int fd, const void *data, size_t size)
{
    errno = EROFS;
    return -1;
}

static off_t vfs_lseek(void *ctx, int fd, off_t off, int whence)
{
    atapi_fs_file_t *f = get_file(ctx, fd);
    if (!f) {
        errno = EBADF;
        return -1;
    }
    int64_t base = whence == SEEK_SET ? 0 : whence == SEEK_CUR ? (int64_t)atapi_fs_tell(f) :
                   whence == SEEK_END ? (int64_t)atapi_fs_size(f) : -1;
    int64_t pos = base + off;
    if (base < 0 || pos < 0) {
        errno = EINVAL;
        return -1;
    }
    pos = MIN((uint64_t)pos, atapi_fs_size(f)); /* no holes on a read-only medium: clamp at the end */
    atapi_fs_seek(f, pos);
    if (pos > (int64_t)((1ULL << (sizeof(off_t) * 8 - 1)) - 1)) {
        errno = EOVERFLOW;
        return -1;
    }
    return pos;
}

static void fill_stat(struct stat *st, bool is_dir, uint64_t size, int64_t mtime)
{
    memset(st, 0, sizeof(*st));
    st->st_mode = is_dir ? (S_IFDIR | 0555) : (S_IFREG | 0444);
    const uint64_t off_max = (1ULL << (sizeof(off_t) * 8 - 1)) - 1;
    st->st_size = MIN(size, off_max);
    st->st_mtime = st->st_atime = st->st_ctime = mtime;
    st->st_blksize = FS_SECTOR;
    st->st_blocks = (size + 511) / 512;
    st->st_nlink = 1;
}

static int vfs_fstat(void *ctx, int fd, struct stat *st)
{
    atapi_fs_file_t *f = get_file(ctx, fd);
    if (!f) {
        errno = EBADF;
        return -1;
    }
    fill_stat(st, false, f->node.size, f->node.mtime);
    return 0;
}

static int vfs_stat(void *ctx, const char *path, struct stat *st)
{
    vfs_ctx_t *c = ctx;
    atapi_fs_stat_t s;
    esp_err_t err = atapi_fs_stat(c->fs, path, &s);
    if (err != ESP_OK) {
        errno = err_to_errno(err);
        return -1;
    }
    fill_stat(st, s.is_dir, s.size, s.mtime);
    return 0;
}

static int vfs_access(void *ctx, const char *path, int amode)
{
    struct stat st;
    if (vfs_stat(ctx, path, &st) != 0) {
        return -1;
    }
    if (amode & (W_OK | X_OK)) {
        errno = EACCES;
        return -1;
    }
    return 0;
}

static DIR *vfs_opendir(void *ctx, const char *name)
{
    vfs_ctx_t *c = ctx;
    vfs_dir_t *vd = calloc(1, sizeof(*vd));
    if (!vd) {
        errno = ENOMEM;
        return NULL;
    }
    esp_err_t err = atapi_fs_opendir(c->fs, name, &vd->d);
    if (err != ESP_OK) {
        free(vd);
        errno = err == ESP_ERR_INVALID_ARG ? ENOTDIR : err_to_errno(err);
        return NULL;
    }
    return &vd->dir;
}

static int vfs_readdir_r(void *ctx, DIR *pdir, struct dirent *entry, struct dirent **out)
{
    vfs_dir_t *vd = (vfs_dir_t *)pdir;
    const char *name;
    bool is_dir;
    long idx;
    if (atapi_fs_readdir_fast(vd->d, &name, &is_dir, &idx) != ESP_OK) {
        *out = NULL;
        return 0;
    }
    memset(entry, 0, sizeof(*entry));
    entry->d_ino = idx + 1;
    entry->d_type = is_dir ? DT_DIR : DT_REG;
    size_t n = strlen(name);
    if (n >= sizeof(entry->d_name)) {
        n = sizeof(entry->d_name) - 1;
        while (n && ((uint8_t)name[n] & 0xC0) == 0x80) {
            n--; /* cut at a UTF-8 character boundary */
        }
    }
    memcpy(entry->d_name, name, n);
    entry->d_name[n] = '\0';
    *out = entry;
    return 0;
}

static struct dirent *vfs_readdir(void *ctx, DIR *pdir)
{
    vfs_dir_t *vd = (vfs_dir_t *)pdir;
    struct dirent *out;
    vfs_readdir_r(ctx, pdir, &vd->de, &out);
    return out;
}

static long vfs_telldir(void *ctx, DIR *pdir)
{
    return atapi_fs_telldir(((vfs_dir_t *)pdir)->d);
}

static void vfs_seekdir(void *ctx, DIR *pdir, long offset)
{
    atapi_fs_seekdir(((vfs_dir_t *)pdir)->d, offset);
}

static int vfs_closedir(void *ctx, DIR *pdir)
{
    vfs_dir_t *vd = (vfs_dir_t *)pdir;
    atapi_fs_closedir(vd->d);
    free(vd);
    return 0;
}

static const esp_vfs_dir_ops_t s_dir_ops = {
    .stat_p = vfs_stat,
    .opendir_p = vfs_opendir,
    .readdir_p = vfs_readdir,
    .readdir_r_p = vfs_readdir_r,
    .telldir_p = vfs_telldir,
    .seekdir_p = vfs_seekdir,
    .closedir_p = vfs_closedir,
    .access_p = vfs_access,
};

static const esp_vfs_fs_ops_t s_ops = {
    .write_p = vfs_write,
    .lseek_p = vfs_lseek,
    .read_p = vfs_read,
    .pread_p = vfs_pread,
    .open_p = vfs_open,
    .close_p = vfs_close,
    .fstat_p = vfs_fstat,
#ifdef CONFIG_VFS_SUPPORT_DIR
    .dir = &s_dir_ops,
#endif
};

esp_err_t atapi_fs_vfs_register(atapi_fs_handle_t fs, const char *base_path, int max_files)
{
    ESP_RETURN_ON_FALSE(fs && base_path && max_files > 0, ESP_ERR_INVALID_ARG, TAG, "");
    ESP_RETURN_ON_FALSE(!fs->vfs, ESP_ERR_INVALID_STATE, TAG, "already registered");
    ESP_RETURN_ON_FALSE(strlen(base_path) <= ESP_VFS_PATH_MAX, ESP_ERR_INVALID_ARG, TAG, "base path too long");
    vfs_ctx_t *c = calloc(1, sizeof(*c) + max_files * sizeof(c->files[0]));
    if (!c) {
        return ESP_ERR_NO_MEM;
    }
    c->lock = xSemaphoreCreateMutex();
    if (!c->lock) {
        free(c);
        return ESP_ERR_NO_MEM;
    }
    c->fs = fs;
    c->max_files = max_files;
    strlcpy(c->base, base_path, sizeof(c->base));
    esp_err_t err = esp_vfs_register_fs(c->base, &s_ops,
                                        ESP_VFS_FLAG_CONTEXT_PTR | ESP_VFS_FLAG_READONLY_FS | ESP_VFS_FLAG_STATIC, c);
    if (err != ESP_OK) {
        vSemaphoreDelete(c->lock);
        free(c);
        return err;
    }
    fs->vfs = c;
    return ESP_OK;
}

esp_err_t atapi_fs_vfs_unregister(atapi_fs_handle_t fs)
{
    ESP_RETURN_ON_FALSE(fs, ESP_ERR_INVALID_ARG, TAG, "");
    vfs_ctx_t *c = fs->vfs;
    ESP_RETURN_ON_FALSE(c, ESP_ERR_INVALID_STATE, TAG, "not registered");
    esp_err_t err = esp_vfs_unregister_fs(c->base);
    if (err != ESP_OK) {
        return err;
    }
    for (int i = 0; i < c->max_files; i++) {
        if (c->files[i]) {
            atapi_fs_close(c->files[i]);
        }
    }
    vSemaphoreDelete(c->lock);
    free(c);
    fs->vfs = NULL;
    return ESP_OK;
}
