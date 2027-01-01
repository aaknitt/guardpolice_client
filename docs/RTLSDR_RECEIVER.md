# RTL-SDR dongle receiver

A cheap receiver built from an RTL-SDR dongle, a USB GPS board with a PPS pin, and one resistor. The dongle and GPS cost us about $45. We run it on an old mini PC.

A dongle has no PPS input, so the GPS pulse goes in through the antenna connector. The PPS pin feeds the coax center through a resistor, and every edge of the pulse shows up in the recording as a click a few microseconds long. The software finds the clicks, uses them as the clock, and erases them from the audio. This is different from the PIN diode idea in `archive/`: nothing switches the antenna off, and about 7 µs is lost at each click instead of a millisecond.

## Read this first

We have built this with one kind of dongle and one kind of GPS board, and we have only checked it at one location. Your parts will probably behave differently. GPS boards sold under the same name come with different chips, pulse lengths and output levels. Dongles differ in tuner, clock and filtering. Even two batches of the same part can differ. So treat every number on this page as what we got, not what you will get.

That is why there are two test programs. `rtlsdr_check.py` tells you if the pulse and the noise are good enough. `compare_receivers.py` tells you if the timing agrees with a receiver that is known to be right. Please run both before you turn on uploads. A receiver that is a few microseconds off puts aircraft in the wrong place for everybody.

## How well ours works

All of this is against one HamGeek receiver at the same house:

| Test | Result |
|---|---|
| 53 calls on two busy channels | 0.1 µs early on average. A typical call was within 0.25 to 0.35 µs |
| Final setup on its new antenna, 6 calls | 0.24 µs early, give or take 0.15 |
| Same signal level into both | About the same timing error from 17 to 26 dB SNR |
| One recording of 49 minutes | All 2,952 pulses found, no samples lost |

## Parts

| Part | What we used | Notes |
|---|---|---|
| Dongle | RTL-SDR Blog V3 | Get one with a TCXO. Other models are untested |
| GPS | GT-U7 board with a u-blox 7 | Needs USB, a PPS pin you can solder to, and a pulse 100 ms long |
| Resistor | 2.2k | Any small one. Have a 1k on hand too |
| Coax | Short SMA male to female RG316 pigtail | You cut into this one to add the resistor |
| SMA T | None | Only for option B below. One male and two female ends |
| Computer | Lenovo M700 mini PC with Ubuntu | Any Linux machine will do. A Raspberry Pi should work just fine too |
| Antenna | Airband antenna | Outside, and as high as you can get it |
| FM filter | Nooelec Distill:FM, optional | Blocks FM broadcast and passes the rest. Only needed if strong FM stations overload the dongle. It made our pulse about 4 dB weaker |

## Wiring

There are two ways to get the GPS pulse into the coax. We built option A. Option B needs no cut in the antenna coax.

### Option A: solder into the coax

![Antenna, coax, resistor joint, optional FM filter, dongle and computer in a row, with the GPS board wired to the joint](diagrams/rtlsdr-wiring.svg)

The signal goes from the antenna through the coax to the resistor joint, then the FM filter if you use one, then the dongle. With the filter after the joint, the pulse and the calls are delayed by the same amount.

This is the joint itself:

![Close-up of the joint: the resistor soldered to the bare center conductor, and the ground wire to the braid](diagrams/rtlsdr-joint.svg)

1. Strip a small window in the middle of the pigtail so you can reach the center conductor and the braid. Push the braid aside, but don't cut it all the way around. It has to stay connected from one end to the other, or noise gets in.
2. Solder one end of the resistor to the center conductor. Keep that lead as short as you can.
3. Run a wire from the other end of the resistor to the PPS pin.
4. Run a wire from GPS ground to the braid.
5. Unplug everything and check the pigtail with a meter. The two outer shells should be connected to each other, and the center should not be connected to the braid. Then cover the joint. Heat shrink over the resistor is fine.

### Option B: use an SMA T

![The antenna and the dongle on two ends of an SMA T, and a short cut pigtail on the third end with the resistor and ground wire](diagrams/rtlsdr-wiring-tee.svg)

1. Get a T with one male and two female ends. The male end goes on the dongle, or on the IN side of the filter. The antenna and the pigtail go on the two female ends, in either order, because all three ends are joined inside.
2. Take a pigtail with a male end and cut it so that no more than 5 cm (2 inches) of coax is left.
3. Strip the cut end. Solder the resistor to the center conductor right where the coax stops, and run a wire from the other end of the resistor to the PPS pin.
4. Run a wire from GPS ground to the braid of the pigtail.
5. Before you connect it, check the pigtail with a meter. The center should not be connected to the braid. From the center pin to the far end of the PPS wire you should read about 2.2k. Then cover the joint.

Don't leave the pigtail long. It hangs off the antenna line and takes away signal. By our math, 5 cm costs about 0.2 dB on 121.5 MHz and 30 cm costs about 4 dB. At around 43 cm it blocks nearly everything. The wire after the resistor matters much less.

A T with two cables on it is heavy for the dongle's small connector, so support it.

### Both options

If you use the FM filter, look at its connectors before you order parts. Ours has a female connector on both sides, and so does the dongle, so you need a male to male SMA adapter or cable between them. Look for a pin in the middle of each male connector too. The ones without a pin are usually RP-SMA and won't make contact.

Some warnings:

- Never connect the PPS pin straight to the coax. The resistor protects the GPS board and the dongle.
- Leave the dongle's bias tee (antenna power) off. It would push voltage back into the PPS pin.
- Our PPS pin is 3.3 V. If yours is 5 V, the pulse will be bigger, so start with a larger resistor.
- Unplug both USB cables before you solder or swap anything.
- Some of the pulse goes back out the antenna. We have not measured how much. 121.5 MHz is an emergency frequency, so use the biggest resistor that locks reliably, don't amplify the pulse, and keep the antenna away from other receivers.

### Picking the resistor

We swapped three values on the same setup within a few minutes of each other, listening on 121.5 MHz:

| Resistor | Pulse strength | Stayed locked |
|---|---|---|
| 4.7k | 19 to 22 dB, jumping around | 39 of 95 seconds |
| 2.2k | 24 dB | 59 of 59 seconds, and 45 of 45 when we put it back |
| 1k | 30 dB | 45 of 45 seconds |

We kept 2.2k. Aim for a steady 24 dB or better with your antenna connected. If you can't get there, look for noise before you go to 1k.

## Where to put things

This cost us the most time, so save yourself the trouble.

Plug the dongle straight into the computer. We had it on a short USB extension cable, and that one cable raised the noise on 121.5 MHz by about 22 dB. The receiver went nearly deaf and the GPS pulse disappeared. The noise came in bursts 9,375 times a second, which is exactly how often the dongle sends a USB packet at 2.4 MS/s. Ferrites helped by 1 or 2 dB. Taking out the cable fixed it. A different cable may be fine, so measure yours.

Spread the parts out. Don't pack the GPS, the dongle and the coax into a tight box next to the computer until you have tested them in that box. And test before you glue anything shut.

Give the GPS a clear view of the sky. On a window sill ours kept losing the pulse. Calls recorded while it's gone are saved without a trusted time.

The GPS board's own USB traffic also leaks in through the pulse wire. It added 3 dB of noise on 121.5 and 7 dB near 132 MHz. The receiver gets around this by opening the GPS port for only a few seconds about once a minute. If you leave another program reading that port, the noise comes back.

## Install

Plug in the GPS so the installer can find it. Then run the normal installer without questions and without starting the service. Uploads stay off.

```bash
curl -fsSL https://raw.githubusercontent.com/aaknitt/guardpolice_client/main/install.sh | bash -s -- --yes --no-service
```

Then set up the computer for the dongle:

```bash
sudo apt install rtl-sdr
# Linux thinks the dongle is a TV tuner. Stop it from grabbing it.
echo 'blacklist dvb_usb_rtl28xxu' | sudo tee /etc/modprobe.d/guardpolice-rtlsdr.conf
# Let the client keep the processor out of deep sleep, which makes it drop samples,
# and keep the modem manager away from a u-blox GPS.
sudo tee /etc/udev/rules.d/60-guardpolice-rtlsdr.rules << 'RULES'
KERNEL=="cpu_dma_latency", GROUP="plugdev", MODE="0660"
SUBSYSTEM=="tty", ATTRS{idVendor}=="1546", ENV{ID_MM_PORT_IGNORE}="1"
SUBSYSTEM=="usb", ENV{DEVTYPE}=="usb_device", ATTR{idVendor}=="1546", ENV{ID_MM_DEVICE_IGNORE}="1"
RULES
sudo usermod -aG plugdev,dialout "$USER"
sudo reboot
```

On a laptop, also stop it from going to sleep: `sudo systemctl mask sleep.target suspend.target hibernate.target`.

In `~/guardpolice_client/config.json`, change these lines and add the `rtlsdr` block:

```json
"receiver": "rtlsdr",
"freqs_mhz": [121.5],
"rx_lo_mhz": 121.8,
"channelizer": "polyphase",
"rtlsdr": {
  "gain_db": 29.7
},
```

`rx_lo_mhz` is where the dongle is tuned. Keep it about 0.3 MHz away from anything you listen to, because a dongle has a false signal right where it is tuned. All your frequencies have to be within about 1 MHz of it. Check that `gps_serial_port` points at your GPS. The name under `/dev/serial/by-id/` is the safest choice because it doesn't change.

## Check the pulse and the noise

With the antenna connected and the client stopped:

```bash
cd ~/guardpolice_client
.venv/bin/python lib/rtlsdr_check.py
```

It records for 30 seconds. Ours prints this:

```
Overload       0.000% of samples at the limit
Noise          -59.2 dBFS on 121.500 MHz
USB noise      0.1 dB swing across a USB packet
GPS pulse      30 dB, 38 of 38 edges usable, locked after 7 s
Dongle clock   +0.38 ppm
Pulse length   100.000 ms
Edge scatter   9 and 15 ns rms, leading and trailing

Nothing looks wrong.
```

- **Overload** should be close to zero. If it isn't, lower `gain_db` or try an FM filter.
- **Noise** has no right answer, because it depends on your gain and your location. Use it to compare. Run the check, change one thing, and run it again. Lower is better.
- **USB noise** should be well under 1 dB. If it's high, the dongle is hearing its own USB traffic.
- **GPS pulse** should be about 24 dB or more, with nearly every edge usable.
- **Pulse length** has to be 100 ms. That is the default on u-blox boards. With most other lengths the pulse isn't found, and the check prints the spacing it does see. It can't tell a 900 ms pulse from a 100 ms one, so look up the setting in the GPS maker's software (u-center for u-blox) if you aren't sure.
- **Edge scatter** was 9 to 15 ns for us. Anything under 100 ns is small next to the error from the voice signal itself.

Run it once with the antenna disconnected too. Noise that goes away was coming in through the antenna. Noise that stays is from the dongle itself, the computer or your wiring.

`--save test.bin` keeps the recording, and `--file test.bin` checks it again later.

## Check the timing

A good pulse doesn't prove the timestamps are right. Every radio has its own delay, and we had to add 6.8 µs (`reference_offset_s`) to make our dongle agree with our HamGeek. Another dongle model may need a different number.

To measure it, run the dongle next to a receiver that already agrees with the network:

1. Leave uploads off on both, and put both on the same busy voice channel. Approach or center works well. 121.5 is too quiet.
2. Use `channelizer: polyphase` and the same `channel_out_rate_hz` on both.
3. Record until you have 20 or more calls that both of them heard.
4. Copy the `recordings` folders to one computer and compare them:

```bash
.venv/bin/python lib/compare_receivers.py known/recordings/126475000 dongle/recordings/126475000
```

It lines up each call by its audio and prints how far apart the two timestamps are. Look at the median, since one short or weak call can be off by a microsecond or more on its own. If the median is more than about 0.3 µs off and stays there on a second run, take it out with `reference_offset_s`. If the dongle is late, make the number smaller.

Don't tune it to a single run. When we restarted our HamGeek's client over and over with the dongle running the whole time, the difference moved by up to about 0.9 µs from one start to the next. Restart the known receiver a few times and use the average.

If you don't have a second receiver nearby, borrow time next to someone who does, or ask before you turn on uploads.

## Start it

Run the installer again. It keeps your `config.json` and sets up the service:

```bash
bash ~/guardpolice_client/install.sh
```

The log should say `GPS clicks found` within about 10 seconds and `UTC second known` a few seconds later:

```bash
tail -f ~/guardpolice_client/logfile/guardpolice.log
```

When the timing checks out, turn on uploads as described in the [README](../README.md#uploading). Use a new API key. Don't share one with another receiver.

## Settings

All of these go in the `rtlsdr` block and are optional.

| Setting | Default | Notes |
|---|---|---|
| `gain_db` | 29.7 | Tuner gain. 40.2 overloaded on strong aircraft for us |
| `device_index` | 0 | Which dongle, if you have more than one |
| `sample_rate_hz` | 2400000 | The only rate we have tested |
| `pps_edge` | `trailing` | The front PPS jack on the HamGeek is inverted, so those receivers time from the end of the pulse, 0.1 s late. That cancels out as long as every receiver does the same. Leave it alone unless the whole network changes |
| `reference_offset_s` | 0.0000068 | See "Check the timing" |
| `click_min_snr_db` | 12 | How strong a click has to be to count while searching |
| `keep_awake` | true | Keep the processor out of deep sleep |
| `iq_silence_s` | 5 | Restart if the dongle sends nothing for this long |

`--replay-file raw.bin --replay-start <UTC seconds>` plays a raw recording through the whole client instead of using the dongle. The start time has to be right to within 0.3 s.

## When it doesn't work

| What you see | What to try |
|---|---|
| `no clicks seen` | Does the GPS have a fix? Most boards blink once a second when they do. Then check the resistor and both wires |
| `candidate clicks, 0 in pairs` | It hears pulses, but not yours. Either noise is burying it or the pulse isn't 100 ms long. Run the check |
| `more than one steady pulse` | Something else pulses in step with the GPS, often enough to be mistaken for it. Find it and turn it off or move away from it |
| `GPS and computer clocks disagree` | The computer's clock is synced to the internet, and the GPS is more than about half a second away from it. If the GPS was just powered up after a long time off, give it 15 minutes. A computer that isn't synced is ignored, so a flat clock battery does no harm |
| Locks, then `GPS clicks lost` | The pulse is weak, the noise comes and goes, or the GPS is losing its fix |
| `usb_claim_interface error` | Something else has the dongle. Stop the client, or check that the TV driver is blacklisted |
| `click spacing jumped` or `processing fell behind` | The computer is losing samples. It can't keep up, or it is dozing off between USB packets. Look for the line `processor sleep states held off` in the log |
| `GPS serial port unavailable` | Wrong `gps_serial_port`, or you aren't in the `dialout` group yet |
| `untrusted_...` in an `_rx.json` file | The call was saved without a trusted time. The rest of the name says why |

## Known limits

- Only for a receiver that stays put. The position is read about once a minute.
- The web page shows the status and the spectrum, but its radio settings are for the Pluto. Change the `rtlsdr` block by hand.
- The level calibration tools are for the Pluto. Dongle calls are uploaded without a gain value, so they never get a range guess.
- We haven't tested two dongle receivers near each other. Both pulses come at the same moment every second, so they might hear each other's.
- The dongle misses more weak calls than the HamGeek when its antenna is worse. On the same signal they were about equal.
