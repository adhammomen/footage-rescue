# footage-rescue

Gets video clips back from a camera or drone SD card that was quick-formatted, when the file tables are gone but the
video data is still on the card.

A quick format only clears the FAT and the root directory. The clips are still there, but nothing says where each one
starts or which clusters belong to it, and on a used card a clip is rarely in one piece. Carving tools that look for
file headers assume a file sits in one piece, so they go wrong at the first gap. This tool uses each clip's own index (the `moov` atom), which says where
every frame starts and how long it is, and places a cluster only if the frames it should hold really start there. Where
a gap could fit in more than one place, it decodes the frames on each side with ffmpeg and keeps the cleaner one.

## Results

Tested on quick-formatted copies of public drone card images from the NIST CFReDS drone set (VTO Labs). The FAT and
root directory were zeroed, and each recovered clip was compared byte for byte with the original.

| Card | Camera | Clips back byte for byte |
|---|---|---|
| DF061 | DJI Phantom 4 Pro V2 | 10 of 10 |
| DF062 | DJI Phantom 4 Pro V2 | 6 of 6 |
| DF049 | DJI Mavic Air | 1 of 1 |
| DF069 | DJI Mavic 2 Pro | 4 of 4 |
| DF080 | DJI Mavic 2 Enterprise | 5 of 6 |
| DF031 | Yuneec H520 | 3 of 3 |
| DF033 | Yuneec H520 | 3 of 3 |

The one miss on DF080 is a 42 KB file that holds only an index and no video.

These are the cards the tool was built and tuned against, so the table shows what it can do, not how it will do on a
camera it has never seen. Other cameras lay out their files differently.

## Help wanted: card images from other cameras

The tool has only seen DJI and Yuneec drone cards. If you have a GoPro, Insta360, Sony, Canon, Panasonic, a dashcam,
an action camera or another drone, a card image from it would help a lot.

The easiest way that keeps your own footage private:

1. Take a spare card and format it in the camera.
2. Record a few short clips (a minute or two each). Delete one or two in the camera, then record a few more, so the
   card has gaps like a real one.
3. Make an image of the whole card (`dd` on Linux or macOS, or a disk imaging tool on Windows) before formatting it
   again.

Then email **contact@adhammomen.com** with the camera model and a download link, or open an issue here. If you've
already lost clips on a card and want to try the tool, get in touch too.

## Use

Needs Python 3 and ffmpeg. Work on an image of the card, never on the card itself.

```
python3 rebuild.py CARD.img OUTDIR
```

Supported now: FAT32 and exFAT cards, MP4 and MOV files with H.264 or H.265 video. It does not help if the card was
fully formatted, overwritten, or the clips were recorded over.

## Testing on your own card images

`judge.py` measures the tool on a card whose tables are still intact:

```
python3 judge.py truth CARD.img            # list every clip with its size, hash and clusters
python3 judge.py wipe CARD.img WIPED.img   # copy with the FAT and root directory zeroed (a quick format)
python3 rebuild.py WIPED.img out/
python3 judge.py score CARD.img out/       # clips back byte for byte
```

`fat.py` reads the file layout of a card image, local or over HTTP ranges. `fat.txt`, `list.json` and `walk.json` list
the NIST drone images and how their files are laid out.

## License

GPL-3.0-or-later. See [LICENSE](LICENSE).
