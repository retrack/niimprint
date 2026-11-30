# B21S over USB (standalone driver)

`usb_print.py` prints PNG images on a **Niimbot B21S** over its USB-C serial port
(USB-CDC). The generic `niimprint` B21 path printed blank labels on a B21S
(firmware 40.x); this driver follows niimbluelib's D110 print task and adds the
fixes below, all verified on hardware.

```sh
pip install pyserial pillow
python b21s/usb_print.py --test                 # check the connection
python b21s/usb_print.py --solid                # one solid-black test label
python b21s/usb_print.py label.png --density 3  # 384x240 px = 50x30 mm label
```

## What was wrong / what fixed it

| Symptom | Cause | Fix |
|---|---|---|
| Paper feeds, nothing printed | `PrintClear` (0x20) before `PageStart` makes the B21S stop responding | don't send it |
| Paper feeds, nothing printed | row headers with black-pixel counts `0,0,0` | send real counts `[0, total_lo, total_hi]` |
| Extra blank label / 2 mm stub after each print | 4-byte `SetPageSize` + `PrintQuantity` (0x15): quantity ignored, printer keeps printing copies until `PrintEnd` | 6-byte `SetPageSize` `[rows, cols, copies]` |
| Job never starts | missing `Connect` handshake | send `03 55 55 c1 01 01 c1 aa aa` first |

Other notes:

- `PrintEnd` is sent as soon as `PrintStatus` reports `page == copies`. Waiting
  longer is harmful if the copy count isn't set (the printer starts another page).
- `0xD3` packets that arrive after `PageEnd` are unsolicited row-count reports; ignore them.
- On macOS the port is `/dev/cu.usbmodem*` and the name can change on reconnect.

References: [niimbluelib](https://github.com/MultiMote/niimbluelib),
[protocol wiki](https://printers.niim.blue/interfacing/proto/),
[niimprint #33](https://github.com/AndBondStyle/niimprint/issues/33).
