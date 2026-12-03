# ShapeCore USB Capture Decoder

This offline tool is separate from the live ROS 2 pipeline. It decodes the
captured raw spectral intensities, not wavelengths or needle curvature.

## Usage

On Ubuntu, install NumPy with `sudo apt install python3-numpy`. From the
repository root, run a paired comparison with captures from the same run:

```bash
python3 ros2_fbg_shape_pipeline_cpp/tools/decode_shapecore_usb.py \
  /path/to/usb.pcapng --ethernet /path/to/ethernet.pcapng \
  --tcp /path/to/shapecore-tcp.bin --output /path/to/spectra.npz
```

Both captures must be little-endian pcapng, using USBPcap and Ethernet
respectively. The capture must include the TCP payload from the start of the
connection. Enable spectrum powers for all four optical cores. The Ethernet
capture supplies frame-arrival timing and must match the raw TCP payload.
Capture uploads and decoded arrays should stay private.

With only the USB capture, omit both TCP options. The decoder uses the longest
steady burst at the most common bulk transfer size for the selected device.
It outputs records in acquisition order without assigning optical-core labels.
The default endpoint is `0x82`; the decoder selects the busiest device on that
endpoint. Capture only the intended interrogator on the selected USB hub.
The decoder rejects a detected loss of record synchronization rather than
attempting to interpolate missing records.

## Output And Validation

The tool prints a JSON summary and optionally writes an `npz` with per-record
`metadata`, `intensity` (512 samples per record), and
`usb_transfer_completion_time` (capture time in Unix seconds, not a sensor
timestamp). Paired mode also stores the TCP counters, statuses, intensity
arrays, frame completion times, and USB record indices used for each comparison.
In paired mode `group_slot` values 0 through 3 identify the four cores and
value 4 identifies the unclassified fifth spectrum.

The observed record length is 1,026 bytes, consisting of one metadata word and
512 intensity words in big-endian order. The header's high nibble rolls over
modulo 16. ShapeCore TCP counters are checked against this nibble and a single
offset from counter to USB record index. The diagnostic correction is the
median per-pixel TCP-minus-USB difference on error-free frames in the first
half. It is evaluated on the second half and is **not** applied to the saved
raw data. Fiber calibration is not used in this comparison.

Regression tests: `python3 -m unittest discover -s tests -p test_shapecore_usb.py -v`.
