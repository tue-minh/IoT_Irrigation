import os
import shutil

Import("env")

def copy_bin(source, target, env):
    src = str(target[0])
    dst_dir = os.path.abspath(os.path.join(env["PROJECT_DIR"], "..", "build", "esp32"))
    os.makedirs(dst_dir, exist_ok=True)
    dst = os.path.join(dst_dir, "firmware.bin")
    shutil.copy2(src, dst)
    print(f"[POST-BUILD] Copied {src} -> {dst}")

env.AddPostAction("$BUILD_DIR/${PROGNAME}.bin", copy_bin)
