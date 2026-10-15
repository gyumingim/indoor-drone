#!/bin/bash
# Build VIO Pose APK without Gradle (run in WSL). Needs ~/android-sdk (platform-35 android.jar, build-tools 35 in android-15/).
set -e
cd "$(dirname "$0")"
SDK=$HOME/android-sdk; JAR=$SDK/android-35/android.jar; BT=$SDK/android-15
AR=libs/arcore-1.44.0
CV=libs/opencv-4.10.0
rm -rf build; mkdir -p build/classes build/gen build/lib/arm64-v8a
$BT/aapt package -f -m -J build/gen -M AndroidManifest.xml -S $AR/res --auto-add-overlay \
  --extra-packages com.google.ar.core -I $JAR -F build/unsigned.apk
javac -source 8 -target 8 -nowarn -classpath $JAR:$AR/classes.jar:$CV/classes.jar -d build/classes $(find src build/gen -name '*.java')
$BT/d8 --lib $JAR --min-api 28 --output build $(find build/classes -name '*.class') $AR/classes.jar $CV/classes.jar
cp $AR/jni/arm64-v8a/*.so $CV/jni/arm64-v8a/*.so build/lib/arm64-v8a/
(cd build && zip -q unsigned.apk classes.dex lib/arm64-v8a/*.so)
$BT/zipalign -f 4 build/unsigned.apk build/aligned.apk
[ -f ./vio.keystore ] || keytool -genkeypair -keystore ./vio.keystore -storepass android -keypass android -alias debug -keyalg RSA -validity 3650 -dname CN=VIO
$BT/apksigner sign --ks ./vio.keystore --ks-pass pass:android --out build/vio.apk build/aligned.apk
ls -la build/vio.apk
