# PlatformIO pre-build script: links the prebuilt tinyh264 H.264 decoder
# (third_party/tinyh264, the VIDEO page's H.264 test) with its hot code in internal RAM.
#
# ESP-IDF's own build of Espressif's esp_h264 component places the decoder's per-macroblock
# functions in IRAM (its linker fragment, ESP_H264_DECODER_IRAM). The Arduino build has no
# linker fragments, so this script does the same by hand: it copies the library for this
# build's chip revision into the build folder and, in the objects listed below, renames the
# code sections .text.* to .iram1.* and the constant tables .rodata.* / .srodata.* to
# .dram1.* - sections the ESP-IDF linker script already places in internal RAM. The
# library's assembly objects are in .iram1 already. Set IRAM_OBJECTS = [] to link the
# library as it is (decoder code runs from flash through the cache).
import os
import re
import shutil
import subprocess

Import("env")  # noqa: F821 (provided by PlatformIO)

# Espressif's list (esp_h264 linker.lf) plus the rest of the per-macroblock path.
# h264bsd_deblocking.c.obj (10 KB) only matters for files with deblocking on (not FASTDEC).
IRAM_OBJECTS = [
    "h264bsd_reconstruct.c.obj",
    "h264bsd_cavlc.c.obj",
    "h264bsd_transform.c.obj",
    "h264bsd_vlc.c.obj",
    "h264bsd_stream.c.obj",
    "h264bsd_intra_prediction.c.obj",
    "h264bsd_inter_prediction.c.obj",
    "h264bsd_macroblock_layer.c.obj",
    "h264bsd_slice_data.c.obj",
]

board = env.BoardConfig()  # noqa: F821
variant = board.get("build.chip_variant", "") or board.get("build.mcu", "")
# "esp32p4_es": chip revisions before v3; "esp32p4": v3.x
lib_variant = "esp32p4_less_v3" if variant.endswith("_es") else "esp32p4"
project = env.subst("$PROJECT_DIR")  # noqa: F821
src_lib = os.path.join(project, "third_party", "tinyh264", lib_variant, "libtinyh264.a")
out_dir = os.path.join(env.subst("$BUILD_DIR"), "tinyh264")  # noqa: F821
out_lib = os.path.join(out_dir, "libtinyh264.a")

toolchain = env.PioPlatform().get_package_dir("toolchain-riscv32-esp") or ""  # noqa: F821
def tool(name):
    path = os.path.join(toolchain, "bin", "riscv32-esp-elf-" + name)
    return path if os.path.exists(path) else "riscv32-esp-elf-" + name

def build_lib():
    work = os.path.join(out_dir, "objs")
    shutil.rmtree(work, ignore_errors=True)
    os.makedirs(work)
    members = subprocess.run([tool("ar"), "t", src_lib], check=True, capture_output=True,
                             text=True).stdout.split()
    subprocess.run([tool("ar"), "x", src_lib], cwd=work, check=True)
    moved = 0
    for obj in IRAM_OBJECTS:
        path = os.path.join(work, obj)
        if not os.path.exists(path):
            print("tinyh264: %s not in the library - left out of IRAM" % obj)
            continue
        headers = subprocess.run([tool("objdump"), "-h", path], check=True, capture_output=True,
                                 text=True).stdout
        renames = []
        for name in re.findall(r"^\s*\d+\s+(\S+)\s", headers, re.M):
            if name == ".text" or name.startswith(".text."):
                renames += ["--rename-section", "%s=.iram1%s" % (name, name[len(".text"):])]
            elif re.match(r"^\.s?rodata(\.|$)", name):
                renames += ["--rename-section", "%s=.dram1%s" % (name, name[name.index("rodata") + 6:])]
        if renames:
            subprocess.run([tool("objcopy")] + renames + [path], check=True)
            moved += 1
    tmp = out_lib + ".tmp"
    if os.path.exists(tmp):
        os.remove(tmp)
    subprocess.run([tool("ar"), "rcs", tmp] + members, cwd=work, check=True)
    os.replace(tmp, out_lib)
    shutil.rmtree(work, ignore_errors=True)
    print("tinyh264: %s, %d objects' code in IRAM -> %s" % (lib_variant, moved, out_lib))

stamp = os.path.join(out_dir, "stamp.txt")
key = "%s|%s|%s" % (lib_variant, os.path.getmtime(src_lib), ",".join(IRAM_OBJECTS))
current = open(stamp).read() if os.path.exists(stamp) else ""
if current != key or not os.path.exists(out_lib):
    os.makedirs(out_dir, exist_ok=True)
    if IRAM_OBJECTS:
        build_lib()
    else:
        shutil.copyfile(src_lib, out_lib)
    with open(stamp, "w") as f:
        f.write(key)

env.Append(LIBPATH=[out_dir], LIBS=["tinyh264"])  # noqa: F821
