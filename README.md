# Soapy SDR module for ka9q-radio

Presents a [ka9q-radio](https://github.com/ka9q/ka9q-radio) `radiod` as a
receive-only SoapySDR device. Each opened device is one radiod channel in IQ
mode, created on open and deleted on close.

## Build

    cmake -B build && cmake --build build && ctest --test-dir build
    sudo cmake --install build

Needs SoapySDR and a C++20 compiler. `avahi-browse` (avahi-utils) is used for
discovery when present.

## Device arguments

| Key | Default | Meaning |
|---|---|---|
| `status` | found by DNS-SD | radiod's status group, `name[:port][,iface]`, e.g. `hf-status.local` |
| `iface` | routing default | network interface to join the multicast groups on |
| `ssrc` | random, >= 0x10000000 | channel SSRC. A given SSRC is commanded as-is, so don't pick one another client uses |
| `data` | radiod's | redirect this channel's RTP to another multicast group |

`SoapySDRUtil --find=driver=ka9q` lists every radiod advertising
`_ka9q-ctl._udp`. With `status=` given, discovery is skipped.

## What maps to what

| SoapySDR | radiod |
|---|---|
| frequency `RF` | `RADIO_FREQUENCY` |
| sample rate | `OUTPUT_SAMPRATE`, rounded by radiod to its block-rate step (usually 400 Hz) |
| bandwidth | `LOW_EDGE`/`HIGH_EDGE`, symmetric; 0 follows the rate (98 %) |
| gain `GAIN`, gain mode | channel `GAIN` (dB) and `AGC_ENABLE`. Default: AGC off, 0 dB |
| `CF32`, `CS16` | `F32`/`S16` in host byte order, 2 channels (I/Q) |
| sensors | `BASEBAND_POWER`, `NOISE_DENSITY`, `IF_POWER`, `AD_OVER`, `RF_GAIN`, ... |
| `readStream` time | Unix ns, from the RTP timestamp and radiod's `RTP_TIMESNAP`/`GPS_TIME` |
| overflow | an RTP sequence gap |

Getters return what radiod reports, not what was requested.

Front-end RF gain and attenuation are read-only sensors: they are shared by
every channel on the radiod, including other users' channels.

## Channel lifetime

radiod has no sessions, so the driver keeps its channel alive itself:

- The channel is created with `LIFETIME` of about 30 s, refreshed by a poll
  every second.
- Closing the device deletes the channel. A crashed client's channel expires
  about 30 s later.
- If radiod restarts, the driver re-creates the channel with its settings.
