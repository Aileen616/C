"""使用官方 Android SDK 和 JDK 构建、签名并验证本地安装包。"""
import argparse
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
from zipfile import ZipFile


APP = Path(__file__).resolve().parent
OUTPUT = APP / "releases" / "H7-Remote-1.0.0.apk"


def run(*args):
    subprocess.run([str(arg) for arg in args], check=True)


def build(sdk, java_home, keystore):
    android = next((path for path in (sdk / "platforms/android-35/android.jar", sdk / "android-35/android.jar")
                    if path.is_file()), None)
    bt = next((path for path in (sdk / "build-tools/35.0.0", sdk / "android-15")
               if (path / "aapt2.exe").is_file()), None)
    if android is None or bt is None:
        raise SystemExit("需要 Android SDK Platform 35 和 Windows Build-Tools 35.0.0。")
    java = java_home / "bin/java.exe"
    javac = java_home / "bin/javac.exe"
    signer = [java, "-jar", bt / "lib/apksigner.jar"]
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    keystore.parent.mkdir(parents=True, exist_ok=True)
    if not keystore.exists():
        run(java_home / "bin/keytool.exe", "-genkeypair", "-keystore", keystore, "-storepass", "android",
            "-keypass", "android", "-alias", "h7-local", "-dname", "CN=H7 Remote Local Build",
            "-keyalg", "RSA", "-keysize", "2048", "-validity", "10000")

    with TemporaryDirectory(prefix="h7-apk-") as temp:
        work = Path(temp)
        classes = work / "classes"
        classes.mkdir()
        resources, unsigned, aligned = (work / name for name in ("res.zip", "unsigned.apk", "aligned.apk"))
        run(bt / "aapt2.exe", "compile", "--dir", APP / "res", "-o", resources)
        run(bt / "aapt2.exe", "link", "-I", android, "--manifest", APP / "AndroidManifest.xml",
            "-A", APP / "assets", "-R", resources, "-o", unsigned)
        run(javac, "--release", "8", "-encoding", "UTF-8", "-classpath", android, "-d", classes,
            *sorted((APP / "src").rglob("*.java")))
        jar = work / "classes.jar"
        with ZipFile(jar, "w") as archive:
            for file in sorted(classes.rglob("*.class")):
                archive.write(file, file.relative_to(classes).as_posix())
        run(java, "-cp", bt / "lib/d8.jar", "com.android.tools.r8.D8", "--lib", android,
            "--min-api", "23", "--output", work, jar)
        with ZipFile(unsigned, "a") as archive:
            archive.write(work / "classes.dex", "classes.dex")
        run(bt / "zipalign.exe", "-f", "4", unsigned, aligned)
        signed = work / OUTPUT.name
        run(*signer, "sign", "--ks", keystore, "--ks-pass", "pass:android",
            "--ks-key-alias", "h7-local", "--v4-signing-enabled", "false", "--out", signed, aligned)
        run(*signer, "verify", "--verbose", signed)
        run(bt / "zipalign.exe", "-c", "4", signed)
        OUTPUT.write_bytes(signed.read_bytes())
    print(OUTPUT)


if __name__ == "__main__":
    local = Path(os.environ["LOCALAPPDATA"]) / "H7Remote"
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sdk", type=Path, default=Path(os.environ.get("ANDROID_HOME", local / "sdk")))
    parser.add_argument("--java-home", type=Path, default=Path(os.environ.get("JAVA_HOME", r"D:\stm32cubemx\jre")))
    parser.add_argument("--keystore", type=Path, default=local / "local.keystore")
    args = parser.parse_args()
    build(args.sdk, args.java_home, args.keystore)
