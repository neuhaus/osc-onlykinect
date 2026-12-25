#!/bin/bash
set -euo pipefail

if [ "$#" -ne 2 ]; then
    echo "usage: $0 <installed output directory> <locally built oscok>" >&2
    exit 2
fi

output="$1"
built="$2"
if [ ! -x "$output/bin/oscok" ]; then
    echo "error: installed executable not found: $output/bin/oscok" >&2
    exit 1
fi
if [ ! -x "$built" ]; then
    echo "error: built executable not found: $built" >&2
    exit 1
fi
if ! command -v patchelf >/dev/null 2>&1; then
    echo "error: patchelf is required to make bundled libraries relocatable" >&2
    exit 1
fi

mkdir -p "$output/lib"
output_absolute="$(cd "$output" && pwd -P)"
declare -A seen=()
queue=("$built")
index=0

while [ "$index" -lt "${#queue[@]}" ]; do
    file="${queue[$index]}"
    index=$((index + 1))
    if ! dependencies="$(ldd "$file" 2>&1)"; then
        echo "error: ldd failed for $file: $dependencies" >&2
        exit 1
    fi
    while IFS= read -r line; do
        line="${line#"${line%%[![:space:]]*}"}"
        [ -n "$line" ] || continue
        case "$line" in
            *"not found"*)
                echo "error: unresolved dependency for $file: $line" >&2
                exit 1
                ;;
        esac
        if [[ "$line" == *" => "* ]]; then
            resolved="${line#* => }"
            resolved="${resolved%% (*}"
        else
            resolved="${line%% (*}"
        fi
        [ -e "$resolved" ] || continue
        name="$(basename "$resolved")"
        case "$name" in
            libc.so.*|libm.so.*|libmvec.so.*|libpthread.so.*|libdl.so.*|librt.so.*|libresolv.so.*|libutil.so.*|libnsl.so.*|libanl.so.*|ld-linux*|linux-vdso*) continue ;;
        esac
        if [ -z "${seen[$name]+present}" ]; then
            seen[$name]=1
            cp -L "$resolved" "$output/lib/$name"
            chmod u+w "$output/lib/$name"
            patchelf --set-rpath '$ORIGIN' "$output/lib/$name"
            queue+=("$resolved")
        fi
    done <<< "$dependencies"
done

dependencies="$(ldd "$output/bin/oscok")"
if grep -q 'not found' <<< "$dependencies"; then
    echo "error: packaged executable has unresolved dependencies:" >&2
    grep 'not found' <<< "$dependencies" >&2
    exit 1
fi
while IFS= read -r line; do
    line="${line#"${line%%[![:space:]]*}"}"
    [ -n "$line" ] || continue
    if [[ "$line" == *" => "* ]]; then
        resolved="${line#* => }"
        resolved="${resolved%% (*}"
    else
        resolved="${line%% (*}"
    fi
    name="$(basename "$resolved")"
    case "$name" in
        libc.so.*|libm.so.*|libmvec.so.*|libpthread.so.*|libdl.so.*|librt.so.*|libresolv.so.*|libutil.so.*|libnsl.so.*|libanl.so.*|ld-linux*|linux-vdso*) ;;
        *)
            canonical="$(readlink -f "$resolved")"
            case "$canonical" in
                "$output_absolute/lib/"*) ;;
                *)
                    echo "error: dependency loaded outside bundle: $resolved" >&2
                    exit 1
                    ;;
            esac
            ;;
    esac
done <<< "$dependencies"

"$output/bin/oscok" --help >/dev/null
echo "Packaged $output:"
ls -1 "$output/bin" "$output/lib"
