idf_component_register(SRCS "src/atapi_host.c"
                            "src/atapi_mmc.c"
                            "src/atapi_cdtext.c"
                            "src/atapi_fs.c"
                            "src/atapi_fs_iso9660.c"
                            "src/atapi_fs_udf.c"
                            "src/atapi_fs_vfs.c"
                       INCLUDE_DIRS "include"
                       PRIV_INCLUDE_DIRS "private_include"
                       REQUIRES usb
                       PRIV_REQUIRES vfs
                       )
