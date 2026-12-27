# Makes PlatformIO build the folder given by custom_sketch in platformio.ini.
from os.path import join

Import("env")

sketch = env.GetProjectOption("custom_sketch")
env.Replace(PROJECT_SRC_DIR=join(env.subst("$PROJECT_DIR"), sketch))
print("Program: " + sketch)
