#!/bin/bash
set -euo pipefail

if [ "$#" -ne 2 ]; then
    echo "usage: $0 <oscok binary> <output directory>" >&2
    exit 2
fi

input="$1"
output="$2"
case "$input" in
    /*) ;;
    *) input="$PWD/$input" ;;
esac
if [ ! -f "$input" ]; then
    echo "error: executable not found: $input" >&2
    exit 1
fi

rm -rf "$output"
mkdir -p "$output"
executable="$output/oscok"
cp "$input" "$executable"
chmod u+w "$executable"

queue_files=("$executable")
queue_sources=("$input")
index=0

while [ "$index" -lt "${#queue_files[@]}" ]; do
    file="${queue_files[$index]}"
    source_file="${queue_sources[$index]}"
    index=$((index + 1))
    own="@loader_path/$(basename "$file")"
    rpaths="$(otool -l "$source_file" | awk '
        /^[[:space:]]*cmd LC_RPATH/ { wanted = 1; next }
        wanted && /^[[:space:]]*path / { print $2; wanted = 0 }
    ')"

    while IFS= read -r dependency; do
        [ -n "$dependency" ] || continue
        [ "$dependency" = "$own" ] && continue
        case "$dependency" in
            /System/*|/usr/lib/*) continue ;;
        esac

        resolved=""
        case "$dependency" in
            @loader_path/*)
                name="$(basename "${dependency#@loader_path/}")"
                resolved="$(dirname "$source_file")/${dependency#@loader_path/}"
                ;;
            @rpath/*)
                relative="${dependency#@rpath/}"
                name="$(basename "$relative")"
                while IFS= read -r rpath; do
                    [ -n "$rpath" ] || continue
                    case "$rpath" in
                        @loader_path) directory="$(dirname "$source_file")" ;;
                        @loader_path/*) directory="$(dirname "$source_file")/${rpath#@loader_path/}" ;;
                        /*) directory="$rpath" ;;
                        *) continue ;;
                    esac
                    if [ -e "$directory/$relative" ]; then
                        resolved="$directory/$relative"
                        break
                    fi
                done <<< "$rpaths"
                ;;
            /*)
                name="$(basename "$dependency")"
                resolved="$dependency"
                ;;
            *)
                echo "error: unsupported dependency '$dependency' in $file" >&2
                exit 1
                ;;
        esac

        if [ -z "$resolved" ] || [ ! -e "$resolved" ]; then
            echo "error: cannot resolve '$dependency' required by $file" >&2
            exit 1
        fi

        bundled="$output/$name"
        if [ ! -e "$bundled" ]; then
            cp -L "$resolved" "$bundled"
            chmod u+w "$bundled"
            install_name_tool -id "@loader_path/$name" "$bundled"
            queue_files+=("$bundled")
            queue_sources+=("$resolved")
        fi
        install_name_tool -change "$dependency" "@loader_path/$name" "$file"
    done <<< "$(otool -L "$file" | awk 'NR > 1 { print $1 }')"
done

for file in "$output"/*; do
    [ -f "$file" ] || continue
    codesign --force --sign - "$file" >/dev/null
done

for file in "$output"/*; do
    [ -f "$file" ] || continue
    own="@loader_path/$(basename "$file")"
    while IFS= read -r dependency; do
        [ -n "$dependency" ] || continue
        [ "$dependency" = "$own" ] && continue
        case "$dependency" in
            /System/*|/usr/lib/*) ;;
            @loader_path/*)
                if [ ! -e "$output/${dependency#@loader_path/}" ]; then
                    echo "error: missing bundled library '$dependency' for $file" >&2
                    exit 1
                fi
                ;;
            *)
                echo "error: unbundled dependency '$dependency' in $file" >&2
                exit 1
                ;;
        esac
    done <<< "$(otool -L "$file" | awk 'NR > 1 { print $1 }')"
    codesign --verify --strict "$file"
done

echo "Packaged $output:"
ls -1 "$output"
