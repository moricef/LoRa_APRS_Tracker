# Tracker LACF 3.0.0-dev.2

This port targets the T-Deck Plus 433 on the 2.13.1+dev raster branch
at `6d04c738`. Its UI version is `2.13.1+dev-LACF3d2`. It uses the
existing 16 MB partition table, 8 MB application slot and LittleFS.

The port follows Tracker experiment `c10b26b9`. The
C codec and its two model tables come from the iGate experiment at
`ae61208` and the proposal at `c6f91d6`. The two endpoints share a codec.
The Python reference provides a separate implementation.

## Radio setup

Under **Tx frame format**, select **LACF 3.0.0-dev.2 (RF test only)**
on both stations. Save and restart. This uses wire type `3C FF 03`.
The Tracker stores 4 in `loraConfig.txFormat` because older experimental
APRS-PPM builds use 3. The iGate stores 3 in `lora.txFormat`. Leave text
selected for ordinary operation. A dev.1 receiver cannot decode dev.2.

The Tracker accepts text, native draft 0 and LACF in this mode. It uses
the escaped destination for APLVGL. The first eligible beacon includes
the four capability bytes, with a one-hour interval after successful
transmission. A relay preserves the input format and previously attached
binary tuples. The Tracker adds no local tuple. It drops undecodable type
03 packets, including unknown models and destination codes.

## Checks

From the repository root, with the dev.2 reference checkout in `$REFERENCE`
and a newline-delimited TNC2 file in `$CORPUS`, run

```sh
sh test/lacf_host/run.sh
python3 test/lacf_host/check_vectors.py "$REFERENCE"
.pio/lacf_host/check corpus < "$CORPUS"
pio run -e ttgo_t_deck_plus_433
```

On 15 December 2026 the host adapter reproduced all 14,495 input lines.
The decoder returned the expected text for 546 dev.2 frames. It refused
51 invalid frames and 537 dev.1 frames. The host test also checks that a
relay preserves an incomplete binary tuple omitted from the screen text.

In the earlier experiment, a TTGO transmitted bytes encoded by the host
adapter. The iGate received them directly and via GENATX. The adapter
decoded the iGate reply captured by two radios. This exercises the Tracker
codec on the host. A physical T-Deck test must still verify radio I/O,
available memory with the UI running, beacon scheduling and relay operation.
