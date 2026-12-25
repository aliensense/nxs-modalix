# Manifest: branch sima-2.1.3

| Field | Value |
|---|---|
| SiMa release | Palette 2.1.3 on eLxr 12, `simaai-palette-modalix` 2.1.3 |
| Kernel | 6.18.3, `uname -r` `6.18.3-modalix` |
| Board | SiMa.ai Modalix SoM on the developer kit's carrier; U-Boot's boot slots `/boot/boot-0/` and `/boot/boot-1/`, base tree `modalix-som.dtb` |
| Kernel tree | `https://github.com/SiMa-ai/simaai-linux` at `65aba29989da02d7612da5484dbbcd50643fdd60`, "SiMa.AI Release 2.1.3" (the tree carries no tags) |
| Tree tarball | `https://codeload.github.com/SiMa-ai/simaai-linux/tar.gz/65aba29989da02d7612da5484dbbcd50643fdd60` |
| Tree tarball sha256 | `598fa95882abf441f20c0054834396ffddc72822d56c29370dc083f9327fdfe3` |
| Configuration | `/boot/config-6.18.3-modalix` of `linux-image-6.18.3-modalix_6.18.3-4837_arm64.deb`, sha256 `1a878c4d686558a7f60812da6dd0bac34dcadd214068fe0c053868ddf7edfb20`, from `https://repo.sima.ai/elxr/deb/release/pool/non-free/l/linux-upstream/` |
| Headers package | `linux-headers-6.18.3-modalix_6.18.3-4837_arm64.deb`, sha256 `775f264110be597b9dee001eb1541113bfc8488c50a9339c141492a911a91f49`, same pool |
| Camera door modules | `nxs-csi2-core`, `nxs-csi2` and `nxs-hub-route` from `nxs-csi2/`, the DKMS package `nxs-csi2` 1.4.0 |

## Build record

| Field | Value |
|---|---|
| Built | container `nxs-modalix-build` (debian:bookworm arm64, gcc 12.2.0-14+deb12u1, binutils 2.40) |
| Configuration against SiMa's | equal but for the toolchain's symbols: `CC_VERSION_TEXT` and the `RUSTC_*` of a rustc SiMa's builder carried, with `CONFIG_RUST` off |
| Image banner | `Linux version 6.18.3-modalix (nxs-modalix@sima-2.1.3) (gcc (Debian 12.2.0-14+deb12u1) 12.2.0, GNU ld (GNU Binutils for Debian) 2.40) #1 SMP PREEMPT 2026-09-22 12:10:32 UTC` |
| `Image` | 36231680 bytes, sha256 `8320105e334897dd47604f27facdb717d310a39b347149e7041a02ed36bdbec0`, the same from two pristine builds |
| vermagic (all three modules) | `6.18.3-modalix SMP preempt mod_unload aarch64` |
| `nxs-csi2-core.ko` sha256 | `d4c2fbabbbb376ed9a4a43bea20f0b82fb60901be41b533b5b4c997aab3fb5b8` |
| `nxs-csi2.ko` sha256 | `8d7860db616f40753d17803b7aff74e4478f7a3bb0c2d6cccc57f3e7789ba973` |
| `nxs-hub-route.ko` sha256 | `357375e0848c92656abe2c26a95b8bf470c41aa3a6173e2ec02335c473cb64ae` |

`builder.sh -c` prints these sums, and the release's `SHA256SUMS.txt` carries the package's.

## The kernel patches

| Patch | Files | Fixes |
|---|---|---|
| `0001-media-simaai-v4l2-video-validate-a-channel-s-link-on-its-stream.patch` | `simaai-v4l2-video.c` | a capture node of virtual channel 1 to 3 fails STREAMON: its link is validated against stream 0's format |
| `0002-media-simaai-guard-capture-and-scratch-buffers-against-dma-overruns.patch` | `simaai-v4l2-video.c`, `dw-axi-dmac-platform.c` | a DMA block that runs past a lost frame end writes into the CMA pool's next buffer: a guard after each capture buffer (`video_guard_mb`) and each scratch buffer (`scratch_guard_mb`), 48 MiB by default |
| `0003-media-simaai-v4l2-video-set-a-capture-node-s-format-on-its-channel.patch` | `simaai-v4l2-video.c` | every capture node's format lands on channel 0 and the receiver's first pixel interface |
| `0004-media-dwc-mipi-csi2-start-a-pixel-interface-s-own-stream.patch` | `dwc-mipi-csi2.c` | a capture node of virtual channel 1 to 3 starts and stops no stream of its source: the receiver reads every stream on pad 1 |
| `0005-media-dwc-mipi-csi2-stop-the-receiver-at-its-last-started-pad-s-stop.patch` | `dwc-mipi-csi2.c` | a stop of the capture on pad 1 stops the receiver under the other pads' captures: the receiver's stop counts the streams of pad 1 alone |

The patches apply in order with `patch -p1 --fuzz=0` onto the tree at the commit above.

## Provenance

The map header `nxs-csi2-map.h` is generated from the map's one source in the `nxs` tool's tree.

Patch 0002 comes from Aliensense's Modalix bring-up, where it sat on further changes to the DMA driver. The patch here applies onto SiMa's stock tree alone. Patches 0001, 0003, 0004 and 0005 are Aliensense's. The first four are the fixes asked of SiMa.

The package carries no binary of SiMa's build. Its kernel is built here from SiMa's public tree, and the corresponding source is that tree at the commit above with `kernel/patches/` and the configuration named above.
