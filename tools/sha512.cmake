#-----------------------------------------------------------------------------
# Copyright (C) Proxmark3 contributors. See AUTHORS.md for details.
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# See LICENSE.txt for the text of the license.
#-----------------------------------------------------------------------------
# Writes <name>.sha512.txt next to BIN, in sha512sum format.
# cmake -DBIN=<image.bin> -P sha512.cmake
#-----------------------------------------------------------------------------
get_filename_component(dir ${BIN} DIRECTORY)
get_filename_component(name ${BIN} NAME)
get_filename_component(base ${BIN} NAME_WE)
file(SHA512 ${BIN} hash)
file(WRITE ${dir}/${base}.sha512.txt "${hash}  ${name}\n")
