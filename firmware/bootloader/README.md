# OTA Bootloader (MCUboot) — Racing Car MCU

Flash map (Renesas RZ/N1, 2 MB flash):

| Region      | Offset    | Size   |
|-------------|-----------|--------|
| MCUboot     | 0x000000  | 64 KB  |
| Slot 0 (run)| 0x010000  | 960 KB |
| Slot 1 (dl) | 0x100000  | 960 KB |
| Scratch     | 0x1F0000  | 64 KB  |

## Update flow
1. ROS 2 `ota_manager` node downloads signed image from cloud.
2. Image streamed to micro-ROS over Wi-Fi in 512-byte chunks (`/ota/chunk` topic).
3. Firmware writes chunks into Slot 1; verifies SHA-256 + image CRC.
4. `boot_set_pending()` marks Slot 1; MCU resets.
5. MCUboot verifies ECDSA-P256 signature, swaps slots, boots.
6. New image calls `boot_set_confirmed()` after self-test, otherwise
   MCUboot reverts on next reset.

## Signing
```bash
imgtool sign --key keys/racing_fw_priv.pem --align 8 --version 1.2.0 \
  --header-size 0x200 --slot-size 0xF0000 build/racing_fw.bin build/racing_fw_signed.bin
```
