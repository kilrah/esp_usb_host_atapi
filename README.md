# esp_usb_host_atapi

ESP-IDF USB Host class driver for **optical drives** (CD/DVD/BD) behind USB mass storage bridges.
It sends SCSI MMC commands (the packet commands ATAPI carries) over **Bulk-Only Transport**. This
gives access to things the generic MSC driver can't do: raw CD-DA audio sectors, TOC, CD-TEXT,
tray control.

It requires ESP-IDF >= 6.0 and the `espressif/usb` component. It has been tested on ESP32-S3 (full speed) with
several drives behind USB-IDE/SATA bridges, and on ESP32-P4 and ESP32-S31 (high speed, 512-byte bulk packets; the
S31 is a preview target in IDF 6.1, so it needs IDF >= 6.1), in a CD player that streams CD audio to I2S. It should work on the ESP32-S2 (same full-speed USB OTG peripheral as the S3;
builds, but untested).

## Installation

```
idf.py add-dependency "kilrah/esp_usb_host_atapi^0.1.0"
```

The [cd_info example](examples/cd_info) prints the drive's identification, the TOC and the CD-TEXT of the
inserted disc. To create a project from it: `idf.py create-project-from-example "kilrah/esp_usb_host_atapi^0.1.0:cd_info"`.

**Power:** optical drives draw more current than a dev board can supply on VBUS, especially at spin-up. Power the
drive and its bridge from their own supply. A drive that enumerates and then drops off the bus is usually a power
problem. Avoid power banks: many short the USB data lines to signal fast charging.

## Files

| File | Content |
|---|---|
| [include/usb/atapi_host.h](include/usb/atapi_host.h) | Public API and types |
| [private_include/atapi_private.h](private_include/atapi_private.h) | Device struct, timeouts, max transfer size |
| [src/atapi_host.c](src/atapi_host.c) | USB Host client, device install, descriptor parsing, Bulk-Only Transport, error recovery |
| [src/atapi_mmc.c](src/atapi_mmc.c) | MMC commands with auto REQUEST SENSE: TUR, wait ready, GESN, READ TOC, READ CD, READ(10), SET CD SPEED, SET STREAMING, MODE SENSE page 2Ah (speed), START STOP UNIT, PREVENT ALLOW |
| [src/atapi_cdtext.c](src/atapi_cdtext.c) | CD-TEXT (READ TOC format 0101b) pack parser |
| [include/usb/atapi_fs.h](include/usb/atapi_fs.h) | File system API (ISO 9660 / UDF, read-only) |
| [src/atapi_fs.c](src/atapi_fs.c) | Mount, path lookup, directory listing cache, file reads |
| [src/atapi_fs_iso9660.c](src/atapi_fs_iso9660.c) | ISO 9660 with Joliet and Rock Ridge names |
| [src/atapi_fs_udf.c](src/atapi_fs_udf.c) | UDF 1.02 - 2.60 |
| [src/atapi_fs_vfs.c](src/atapi_fs_vfs.c) | ESP-IDF VFS binding (`fopen`, `opendir`, `stat` ...) |

## Usage

```c
// After usb_host_install():
const atapi_host_driver_config_t cfg = {
    .create_background_task = true, .task_priority = 5, .stack_size = 4096,
    .core_id = tskNO_AFFINITY, .callback = my_event_cb,
};
atapi_host_install(&cfg);

// In my_event_cb: ATAPI_DEVICE_CONNECTED gives event->device.address -> forward to a task:
atapi_host_device_handle_t dev;
atapi_host_install_device(address, &dev);         // claims interface, INQUIRY, checks type 0x05

if (atapi_host_wait_ready(dev, 30000) == ESP_OK) {
    static atapi_toc_t toc;
    atapi_host_read_toc(dev, &toc);

    static atapi_cd_text_t text;                   // ~3.3 KB
    if (atapi_host_read_cd_text(dev, &text) == ESP_OK) {
        printf("%s\n", text.text[ATAPI_CDTEXT_TITLE][0] ?: "");   // [0] = album, [n] = track n
        atapi_cd_text_free(&text);
    }

    uint8_t *buf = malloc(16 * ATAPI_CD_AUDIO_SECTOR_SIZE);
    atapi_host_read_cd_audio(dev, toc.tracks[0].lba, 16, buf); // 16-bit LE stereo, 44.1 kHz
}

// On ATAPI_DEVICE_DISCONNECTED: atapi_host_uninstall_device(event->device.handle)
```

Every command function is thread-safe: calls are serialized per device with a mutex.

### Data discs: files

`usb/atapi_fs.h` reads the file system of a CD, DVD or BD: ISO 9660 (with Joliet or Rock Ridge names, preferred
in that order: Rock Ridge, Joliet, plain) and UDF 1.02 - 2.60 (DVD-Video, BD, discs burned with UDF). With the default
config, UDF is used if the disc has it, otherwise ISO 9660, and the file system is looked for in the last data
track, so multi-session discs and the data session of an Enhanced CD work.

```c
atapi_fs_handle_t fs;
if (atapi_fs_mount(dev, NULL, &fs) == ESP_OK) {          // disc must be ready
    atapi_fs_dir_t *dir;
    atapi_fs_stat_t st;
    atapi_fs_opendir(fs, "/VIDEO_TS", &dir);             // names match without regard to ASCII case
    while (atapi_fs_readdir(dir, &st) == ESP_OK) {
        printf("%s %llu
", st.name, st.size);           // UTF-8
    }
    atapi_fs_closedir(dir);

    atapi_fs_file_t *f;
    atapi_fs_open(fs, "/VIDEO_TS/VTS_01_1.VOB", &f);
    atapi_fs_read(f, buf, len, &n);                      // whole sectors go straight into buf
    atapi_fs_map(f, offset, &lba, &run);                 // or read sectors yourself with atapi_host_read_data()
    atapi_fs_close(f);

    atapi_fs_vfs_register(fs, "/cd", 4);                 // optional: fopen("/cd/README.TXT", "r") ...
    atapi_fs_unmount(fs);                                // also unregisters the VFS
}
```

Directory listings are kept in a small cache (4 directories) and, like all buffers of the file system code, in
PSRAM when there is some. The VFS uses 32-bit `off_t`: files of 2 GB or more need the direct API.

### Errors

| Code | Meaning |
|---|---|
| `ESP_ERR_ATAPI_CHECK_CONDITION` | The drive rejected the command. The sense data was fetched automatically: `atapi_host_get_last_sense()`, `atapi_sense_to_str()` |
| `ESP_ERR_ATAPI_NO_MEDIUM` | Sense 02/3A. ASCQ 01 = tray closed, 02 = tray open |
| `ESP_ERR_ATAPI_NOT_READY` | `atapi_host_wait_ready()` timed out (disc still spinning up) |
| `ESP_ERR_ATAPI_TRANSPORT` | USB / BOT failure. Recovery has already been attempted |
| `ESP_ERR_INVALID_STATE` | Device gone |
| `ESP_ERR_NOT_FOUND` | (`read_cd_text`) The disc has no CD-TEXT |

## Design notes

- **Interface matching:** mass storage class, subclass 0x02 (SFF-8020i/ATAPI), 0x05 (SFF-8070i) or
  0x06 (SCSI transparent), protocol 0x50 (BOT), any alternate setting. UAS-capable bridges expose BOT on alt 0.
  The peripheral type must be 0x05 (CD/DVD), otherwise `install_device` returns `ESP_ERR_NOT_SUPPORTED`.
- **12-byte CDB padding** for subclass 0x02/0x05 bridges. Linux does the same (`USB_SC_8020`).
- **Transfer size:** each BOT data phase is limited to `ATAPI_MAX_XFER_SIZE` = 16 × 2352 = 37632 bytes.
  Larger reads are split internally. The transfer buffer and every IN transfer are rounded up to the bulk IN
  endpoint's max packet size (64 at full speed, 512 at high speed), so the size doesn't have to be a multiple
  of it: a reply that isn't ends with a short packet. Data is copied out of the USB DMA buffer,
  so caller buffers can live in PSRAM. That buffer (~37 KB of internal DMA-capable RAM) is allocated once per
  device, at full size, in `install_device`: growing it later could fail on a fragmented heap.
- **BOT error handling:** a STALL in the data phase is cleared, then the CSW is read. A STALL on the CSW
  triggers one retry. An invalid CSW, a phase error or a timeout triggers Reset Recovery (class request 0xFF + clear
  both endpoints). On CHECK CONDITION the driver issues REQUEST SENSE automatically.
- **Exact allocation lengths for variable-size replies:** READ TOC first reads 12 bytes (header + first
  descriptor), then exactly the length the header reports, like Linux `sr`. CD-TEXT does the same. A JMicron
  USB-IDE bridge (VID 0x152d PID 0x2338, JLMS XJ-HD165H drive) did not end the data phase with a short packet
  when the allocation length was larger than the reply: the bulk IN timed out after 30 s on every TOC read.
  Keep this in mind for new commands with variable-length replies.
- **TOC validation:** the entry count must match the header's first/last track, track numbers must be consecutive,
  and addresses must increase up to the lead-out. Otherwise the TOC is re-read (3 attempts) and dumped at warning
  level. Once, the JMicron bridge returned a TOC with CSW bytes (`USBS`) in the middle of the data.
- **Sessions:** after the TOC, the session info (format 0001b, fixed 12 bytes) is read. On a multi-session disc
  (Enhanced CD: audio in session 1, data track in session 2), the full TOC (format 0010b, header first, then the
  exact length) gives each session's lead-out (point A2h), which becomes `end_lba` of the session's last track.
  The gap up to the next session (11400 sectors after session 1) has no readable sectors: READ CD fails there
  with ILLEGAL REQUEST 64/00. Without a usable full TOC, those 11400 sectors are assumed.
  If the bus delivers a different byte count than the CSW residue implies, `atapi_host` logs a warning.
- **Timeouts:** CBW 5 s, normal commands 10 s, TOC/CD-TEXT/reads/eject 30 s. INQUIRY at install retries every
  3 s for up to ~60 s, because the bridge may not answer while the drive is busy.

### Data toggle workaround (important)

`CLEAR_FEATURE(ENDPOINT_HALT)` resets the **device's** data toggle to DATA0. The ESP USB Host
library (`espressif/usb` 1.6.0, `hcd_dwc.c`) does **not** reset the host channel's toggle on
`usb_host_endpoint_clear()`. The DWC channel PID is only set to DATA0 when a pipe is allocated.
After a clear, host and device were out of sync about half the time. The host then silently dropped
every IN packet as a duplicate, so every following CSW timed out and Reset Recovery could never fix it.

The fix is in `clear_halt_ep()` / `sync_ep_out_toggle()` in `atapi_host.c`. On a data or CSW STALL, it clears
**only the stalled endpoint** on the device (per USB BOT 6.7.2.3 / 6.7.3.3 — clearing a non-stalled EP OUT
mid-command before reading the CSW hangs EP0 permanently on stricter bridges such as `1c6b:a222`), then
**releases and re-claims the interface** so the host pipes start at DATA0. Once the CSW completes, if EP IN
was cleared and `pkts_out` is odd, it sends `CLEAR_FEATURE(ENDPOINT_HALT)` to EP OUT to bring the device's
EP OUT toggle back to DATA0 as well.
To test it, issue several READ CD commands beyond the lead-out in a row (each one stalls the data phase).
Normal reads afterwards must still succeed.

The stock `usb_host_msc` driver has the same latent bug. It may be worth reporting upstream (esp-usb).

## Tested hardware

| Bridge | Drive | Notes |
|---|---|---|
| JMicron 152d:2338, USB-IDE | JLMS XJ-HD165H (DVD-ROM) | Works well; honours SET CD SPEED. Needed the exact allocation lengths (above) |
| JMicron 152d:2338, USB-IDE | TSSTcorp SH-S182M (DVD writer) | Works, but reads audio at full speed whatever the speed commands say, and wedges after a USB re-enumeration without power cycle (host reset); see below |
| (built in) | HP USB laptop drive | Works; can't close its own tray |
| Initio 13fd:0840, USB-SATA | HL-DT-ST DVDRAM GUE0N (rev 1.00) | Works on ESP32-S3 (CD-R and CD-RW); scanning CD-TEXT on CD-RW can take >10 s |
| 1c6b:a222 (built in) | slimtype eTDU108 (rev SL06, USB DVD-ROM) | Works on ESP32-S3 (CD-R and CD-RW); hangs EP0 if `CLEAR_FEATURE(ENDPOINT_HALT)` is sent to non-stalled EP OUT before reading the CSW |

If a timed-out transfer can't be cancelled (the ESP USB Host library can't halt or flush EP0, so a hung control
transfer never completes), the device is marked unusable: further commands fail at once with
`ESP_ERR_ATAPI_TRANSPORT` and `install_device` returns an error instead of blocking. Only a power cycle of the
drive (or of VBUS, if the board can switch it) helps then. Such a device stays open after it is uninstalled (or
after `install_device` failed): the stack still owns the transfer, and IDF asserts when a device is closed with a
control transfer in flight. It is closed and freed by `atapi_host_handle_events()` once the transfer comes back,
which happens when the drive is unplugged or power-cycled.

## Limitations / TODO

- Single LUN (LUN 0) only.
- CD-TEXT: only block 0 (first language) is parsed. Charset ISO 8859-1 is converted to UTF-8, with bytes 0x80-0x9F
  decoded as Windows-1252 (burning software such as AnyBurn writes ’ “ ” – — … € ™ there; they are C1 control
  characters in ISO 8859-1). MS-JIS / double-byte text is passed through raw. CRC is not checked.
- READ CD does not request C2 error pointers or sub-channel data.
- No support for suspend/resume events.
- File system: read-only. No UDF virtual partitions (VAT: incrementally written, unclosed CD-R/DVD-R) and no UDF
  sparing table remapping (sparable partitions are read as physical, fine for discs without remapped packets). ISO 9660
  directories relocated by Rock Ridge (trees deeper than 8 levels) are not shown. No ISO 9660 interleaved files.

## License

Apache-2.0, see [LICENSE](LICENSE).

This driver was written with AI assistance (Claude by Anthropic), directed, reviewed and tested on hardware by the
author.
