# Debian packaging

Set the package version, maintainer (name and email), summary and section
in metadata.cmake. Commit those edits before invoking Feral.

Install the host prerequisites: CMake/CPack, a C++ compiler, dpkg and dpkg-dev.

~~~sh
feral package
~~~

Or without Feral:

~~~sh
cmake -S . -B build/release -DCMAKE_BUILD_TYPE=Release
cmake --build build/release --target deb
~~~

Inspect the resulting package with dpkg-deb --info and dpkg-deb --contents.
Install locally using apt install ./path-to-package.deb if desired.
Add application-specific runtime assets, licenses and other files via
CMake install rules with COMPONENT feral_runtime. Declare dependencies
not inferred by dpkg-shlibdeps in metadata.cmake.
This is binary packaging, not a Debian source package or archive submission.
