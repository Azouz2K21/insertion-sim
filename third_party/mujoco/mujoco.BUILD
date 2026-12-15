load("@rules_cc//cc:defs.bzl", "cc_import", "cc_library")

# The linker looks for libmujoco.so, the loader for its soname libmujoco.so.4.1.0.
cc_import(
    name = "libmujoco",
    shared_library = "lib/libmujoco.so",
)

cc_import(
    name = "libmujoco_soname",
    shared_library = "lib/libmujoco.so.4.1.0",
)

cc_library(
    name = "mujoco",
    hdrs = glob(["include/mujoco/*.h"]),
    includes = ["include"],
    visibility = ["//visibility:public"],
    deps = [
        ":libmujoco",
        ":libmujoco_soname",
    ],
)
