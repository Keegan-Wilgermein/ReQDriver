# ReQDriver

A macOS audio driver (an AudioServerPlugIn) that publishes two devices:

- **Re-Q:** an output that apps play to. It's the one in Sound settings.
- **Re-Q Loopback:** a hidden input carrying the same audio, for a host app to
  read back, process, and play to real outputs.

It's derived from [BlackHole](https://github.com/ExistentialAudio/BlackHole)
by Existential Audio, and licensed under the GNU GPL v3 (see `LICENSE`).
It is not BlackHole and uses none of its name or branding.

## Added Properties

| Property | What |
|---|---|
| Stream format | 1–256 channels at any supported rate, set like any device's format. Both devices change together. |
| `kAudioDevicePropertyLatency` / `'ReQl'` | The presentation latency players see and delay video by. A host that adds its own delay (processing, Bluetooth outputs) sets it to the total, so video stays in sync. |
| Volume and mute | Never touch the audio. The volume reports 0.999: a volume key moves it for a moment, and it goes back 100 ms after the last press. The mute stays where it's set, so macOS shows it and the mute key toggles it. Each press is reported as `'ReQk'`. |
| `'ReQk'` | `{seq, direction, muted}`: the last volume or mute key press, as up, down or mute, and where the mute is now. `seq` counts presses, so repeats in the same direction all come through. |
| `'ReQr'` | Rate lock, in Hz (0 = off). While locked, "Re-Q" offers only that rate (the hidden loopback and its stream still list every rate, for Re-Q's own picker), and both refuse any other rate. |
| `'ReQa'` | Whether anything playing to the output is audible, above −80 dBFS, with a 150 ms hold. |
| `'ReQA'` | Each app playing to the output: `{pid, bundle, audible, channels, used}`. `used` lists the channels it has put sound on (above −80 dBFS) since it started playing, counted from 1, and `channels` is the highest of them, or 0 before there are any. They only grow, until the app stops and starts again, or the channel layout changes: then they start again 2 seconds later, once apps have moved to the new one. |
| `'ReQm'` | Apps routed onto their own lanes: an array of `{pids, lane, width}`. A routed app's first `width` channels are taken out of the mix and carried on lanes `lane…lane+width-1` of the loopback, after its main channels. Any channels past those stay in the mix. Routes only apply while the loopback is being read, so with nothing reading it every app is heard as normal. |
| `'ReQv'` | The driver's version. |
| Preferred channel layout | The speaker on each channel. Settable, and kept across restarts. |
| IO buffer size | Standard and handled by CoreAudio: set it per process on the loopback. |

Custom properties are CFPropertyLists on the output device (UID
`ReQ_Output_UID`). The loopback's UID is `ReQ_Loopback_UID`; it's hidden, so
find it with `kAudioHardwarePropertyTranslateUIDToDevice`.

The loopback carries lanes after the output's channels: four times the
output's channel count, at most 256, so four apps fit at the output's full
width up to 64 channels (two at 128, one at 256). The lane count is the
loopback's width minus the output's. Lanes nothing is routed to are silent.

A route can be narrower than its app: channels past its width, or past the
last lane, stay in the mix at full level, on the channels they were on. So an
app routed past the lanes there are now is heard whole in the mix. A route that
changes lane or width goes by way of the mix, 40 ms out and 40 ms back in, with
nothing lost.

The channel count and sample rate are kept across CoreAudio restarts. The
latency and rate lock aren't, because they belong to whatever set them.

## Building

```
make            # build/ReQ.driver
make debug      # with logging to the system log ("ReQDriver:")
make test       # build and run the tests on this Mac, without installing
make sign       # sign with your Developer ID Application identity
make notarize   # sign, notarize and staple (needs NOTARY_KEYCHAIN_PROFILE)
make pkg        # signed installer; notarized when NOTARY_KEYCHAIN_PROFILE is set
```

macOS won't load the driver unless it's signed and notarized.

## Installing

```
./install.sh    # copies build/ReQ.driver into /Library/Audio/Plug-Ins/HAL and restarts CoreAudio
./uninstall.sh
```

Both need admin rights.
