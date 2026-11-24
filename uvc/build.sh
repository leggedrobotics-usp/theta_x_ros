#!/bin/bash
set -euo pipefail
src=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
prefix=${1:?Specify an install prefix}
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
git clone --quiet --branch theta_uvc https://github.com/ricohapi/libuvc-theta.git "$work/libuvc"
git -C "$work/libuvc" checkout --quiet e4c9786
"$src/apply-libuvc-patch.sh" "$work/libuvc"
git clone --quiet https://github.com/ricohapi/libuvc-theta-sample.git "$work/sample"
git -C "$work/sample" checkout --quiet f8c3caa
cmake -S "$work/libuvc" -B "$work/build" -DCMAKE_INSTALL_PREFIX="$prefix" \
    -DCMAKE_INSTALL_LIBDIR=lib -DCMAKE_BUILD_TYPE=Release -DCMAKE_POLICY_VERSION_MINIMUM=3.5
cmake --build "$work/build" --parallel
cmake --install "$work/build"
sample="$work/sample/gst/thetauvc.c"
# Ricoh's sample also needs the THETA X live-mode USB product ID.
sed -i 's/#define USBPID_THETAZ1_UVC 0x2715/#define USBPID_THETAZ1_UVC 0x2715\n#define USBPID_THETAX_UVC 0x2717/; s/|| desc->idProduct == USBPID_THETAZ1_UVC)/|| desc->idProduct == USBPID_THETAZ1_UVC\n\t\t\t|| desc->idProduct == USBPID_THETAX_UVC)/' "$sample"
install -d "$prefix/bin"
gcc -O2 -I"$prefix/include" -I"$work/sample/gst" "$src/theta_dump.c" "$sample" \
    -o "$prefix/bin/theta_dump" -L"$prefix/lib" -luvc -Wl,-rpath,"$prefix/lib"
