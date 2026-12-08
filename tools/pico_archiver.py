Import("env")

build_program = env.BuildProgram


def build_with_gcc_archiver(env):
    # Set after platform setup and before library environments are cloned.
    env.Replace(AR="arm-none-eabi-gcc-ar", RANLIB="arm-none-eabi-gcc-ranlib")
    return build_program()


env.AddMethod(build_with_gcc_archiver, "BuildProgram")
