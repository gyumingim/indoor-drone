#!/bin/bash
# Download ARCore 1.44.0 and OpenCV 4.10.0 Android AARs into libs/ (not in git: ~270 MB unpacked).
set -e
cd "$(dirname "$0")"
mkdir -p libs
get() {  # url dir
  [ -d "libs/$2" ] && return
  curl -fL -o libs/tmp.aar "$1"
  mkdir -p "libs/$2" && (cd "libs/$2" && unzip -oq ../tmp.aar) && rm libs/tmp.aar
}
get https://dl.google.com/android/maven2/com/google/ar/core/1.44.0/core-1.44.0.aar arcore-1.44.0
get https://repo1.maven.org/maven2/org/opencv/opencv/4.10.0/opencv-4.10.0.aar opencv-4.10.0
ls libs
