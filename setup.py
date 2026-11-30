"""Package the existing generic backend without installing the mission tree."""
from pathlib import Path

from setuptools import setup
from setuptools.command.build_py import build_py


class SitlBuild(build_py):
    modules = frozenset(("__init__", "build", "bridge", "runtime", "flow", "control"))
    profiles = ("diagnostic", "ekf", "flow", "mtf", "combined")

    def find_package_modules(self, package, package_dir):
        return [entry for entry in super().find_package_modules(package, package_dir)
                if entry[1] in self.modules]

    def run(self):
        super().run()
        destination = Path(self.build_lib) / "rm27_px4_sitl" / "profiles"
        self.mkpath(str(destination))
        for name in self.profiles:
            self.copy_file(f"configs/px4/{name}.json", str(destination / f"{name}.json"))


setup(cmdclass={"build_py": SitlBuild})
