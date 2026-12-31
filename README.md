# nc-raw

The RAW helper that ships with North Cull, a photo culling app for Windows and Mac. North Cull starts it as a separate program and reads what it prints, so you can replace `nc-raw` (`nc-raw.exe` on Windows) in the app's folder with your own build.

It is built on [rawler](https://github.com/dnglab/dnglab) and only ever opens files for reading.

## Use

```
nc-raw <file>                 the whole photo
nc-raw <file> <x>,<y>,<w>,<h> that part first, then the whole photo
nc-raw --rgb16 <file>         the whole photo, 16 bits a channel
nc-raw --base <file> <side>   linear light in the camera's own colour, for editing (0: full size)
nc-raw --wb                   file names on stdin, one per line; answers "<kelvin> <tint>" or "-" for each
```

The picture comes out on stdout as `NCRW`, width and height (little-endian u32), then RGB, 8 bits a channel, in sensor orientation. The top of `src/main.rs` describes the part format. Errors go to stderr with exit code 1.

It takes 8 GB of memory at most, and 3 GB in one piece, so a damaged file that claims an impossible size ends the program instead of filling the computer (`src/cap.rs`). A 150-megapixel RAW needs about 5.2 GB.

`--wb` gives the white balance as shot in the numbers Lightroom shows. Checked on 200 photos from one Sony A7 III: temperature within about 1 %, tint within 1. Other cameras are not checked.

## Build

```
cargo build --release
```

## License

LGPL 2.1 or later, see `LICENSE`. rawler is LGPL 2.1.
