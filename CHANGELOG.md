# Changelog

## 0.2.2

- A drive that hung at connection (INQUIRY timed out and the control transfer of the reset recovery couldn't be
  cancelled; a TSSTcorp SH-S182M behind a JMicron bridge after an ESP restart) crashed the ESP:
  `atapi_host_install_device()` closed the USB device while that transfer was still in flight, and IDF's
  `usbh_dev_close()` asserts on that. Such a device (also on `atapi_host_uninstall_device()`) is now kept open,
  and `atapi_host_handle_events()` closes and frees it once the stack returns the transfer, when the drive is
  unplugged or power-cycled. Before, the uninstall path leaked the device context for good.
  `atapi_host_uninstall()` returns `ESP_ERR_INVALID_STATE` while such a device is still open.

## 0.2.1

- `atapi_host_install_device()` on a device that isn't an optical drive (a USB stick, a card reader) left its bulk
  endpoints' data toggles where the INQUIRY had moved them. The next driver to claim the interface (e.g.
  `usb_host_msc`) starts its pipes at DATA0, so the device dropped its first command as a duplicate and the command
  timed out. The driver now counts the packets on each bulk endpoint and, before turning a device down, sends short
  commands (INQUIRY, TEST UNIT READY) until both have moved an even number of packets since the pipes were
  allocated. CLEAR_FEATURE(ENDPOINT_HALT) would be the standard way, but a USB stick ignored it on an endpoint that
  wasn't halted.
- That rejection is logged at info level instead of as an error: it is the expected answer when an application
  offers every Bulk-Only device to this driver first.

## 0.2.0

- New: read-only file system access for data discs (`usb/atapi_fs.h`): ISO 9660 with Joliet and Rock Ridge names,
  and UDF 1.02 - 2.60 (physical, sparable and metadata partitions). Mount (by default the last data session),
  `stat`, directory listing, file reads straight into the caller's buffer, `atapi_fs_map()` for the disc address of
  a file offset, and an optional ESP-IDF VFS mount. The component now requires `vfs` (privately).

## 0.1.4

- Multi-session discs (Enhanced CD / CD-Extra): `atapi_toc_track_length()` included the gap before the next
  session (first session lead-out, next lead-in and pregap: 11400 sectors, 2:32) in the last track of a session,
  so reading the end of the last audio track failed with "Illegal mode for this track". The TOC entries now have
  `end_lba` (the next track's start, or the lead-out of the track's session) and `session`, and the TOC has
  `num_sessions`. `atapi_host_read_toc()` reads the session info (format 0001b) and, on a multi-session disc, the
  full TOC (format 0010b) for each session's lead-out. Without a full TOC, the Blue Book gap is assumed.

## 0.1.3

- ESP32-S31 added to the supported targets (preview target in ESP-IDF 6.1). Tested on an
  ESP32-S31-Function-CoreBoard-1, USB 2.0 OTG high-speed port, with an HP BD ROM BC-5501H behind an Initio bridge:
  TOC, a 41-track CD-TEXT and continuous CD-DA playback work unchanged.

## 0.1.2

- ESP32-P4 added to the supported targets. Tested on its high-speed USB-OTG port (512-byte bulk packets) with an
  HP BD ROM BC-5501H behind an Initio bridge: TOC, CD-TEXT and continuous CD-DA playback work unchanged, since
  transfer buffers and IN transfers were already rounded up to the endpoint's max packet size.
- README: the "full-speed only" limitation is removed and the transfer size note explains the rounding.

## 0.1.1

- Fix: audio reads failed with "No memory for transfer" after reading a large CD-TEXT (e.g. a 41-track
  compilation), although enough internal RAM was free. The bulk transfer buffer grew on demand, and the heap
  fragmented around it. It is now allocated once at full size when the device is installed.

## 0.1.0

First release.

- Bulk-Only Transport with Reset Recovery and automatic REQUEST SENSE; works around a data toggle desync
  after CLEAR_FEATURE(ENDPOINT_HALT) in the ESP USB Host library.
- MMC commands: INQUIRY, TEST UNIT READY / wait ready, GET EVENT STATUS NOTIFICATION, READ TOC (exact
  allocation lengths, validated), CD-TEXT, READ CD (CD-DA), READ(10), SET CD SPEED, SET STREAMING,
  MODE SENSE page 2Ah, START STOP UNIT, PREVENT ALLOW MEDIUM REMOVAL, raw CDB pass-through.
- A transfer that can't be cancelled (wedged bridge) no longer blocks forever: the device is marked unusable.
- Shutdown handler: lets a running command finish before `esp_restart()`.
