# Store listing

The words and pictures for FauxPi's store pages, kept in the repository so
a change is reviewable rather than typed into a web form and forgotten.

## The files

One directory per store, holding exactly what goes into that store's form
and nothing else to go looking for. Text is plain, ready to paste.

| File | Where it goes | Limit |
|---|---|---|
| `snapcraft/title.txt` | Snap Store ▸ Listing ▸ Title | 40 characters |
| `snapcraft/summary.txt` | Snap Store ▸ Listing ▸ Summary | 78 characters |
| `snapcraft/description.txt` | Snap Store ▸ Listing ▸ Description | 4,096 characters |
| `snapcraft/icon.png` | Snap Store ▸ Listing ▸ Icon | 256 × 256 |
| `snapcraft/screenshots/` | Snap Store ▸ Listing ▸ Images | up to 5 |
| `app-store/whats-new.txt` | App Store ▸ What's New in This Version | 4,000 characters |
| `app-store/subtitle.txt` | App Store ▸ Subtitle | 30 characters |
| `app-store/description.txt` | App Store ▸ Description | 4,000 characters |
| `app-store/screenshots/mac/` | App Store ▸ Mac | 1–10 (16:10, e.g. 2560 × 1600) |

The lengths are the limits Snapcraft checks in `snapcraft.yaml`. Check the
dashboard for the image rules before uploading new pictures.

## Where it comes from

The Snap Store fills the title, summary and description from the snap the
first time one is uploaded (`snap/snapcraft.yaml`), and the dashboard's
own copy wins after it is edited there. These files are the dashboard's copy. The description is the same as the
snap's, so the two stay in step.

`icon.png` is `data/io.github.fauxpi.Fauxpi.svg` drawn at 256 × 256:

```sh
inkscape data/io.github.fauxpi.Fauxpi.svg --export-type=png \
  --export-width=256 --export-height=256 --export-filename=store/snapcraft/icon.png
```

`screenshots/dazzle.png` is a Raspberry Pi 3 running Dazzle, with the
board sheet open over its HDMI display, and `screenshots/pico.png` a Pico 2 with an LCD on its I2C bus:
its pins over time, and what the display shows. They are the same pictures
as the README's.

## The words

Say what it does for somebody who has never heard of it: it runs Raspberry
Pi software without a Raspberry Pi. The description leads with that, then
the boards, then a short list of what it does. It claims nothing FauxPi does not do —
every line is a feature in the code today — and stays short of the limit,
because nobody reads 4,000 characters of a store page.
