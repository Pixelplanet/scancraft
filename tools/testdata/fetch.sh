#!/usr/bin/env bash
# Fetches ScanCraft's shared test data sets (GitHub release assets listed in testdata/sets.txt).
#
#   tools/testdata/fetch.sh [--dest DIR] [--list] [SET ...]
#
# Without SET it fetches every set in the manifest. DIR defaults to $SCANCRAFT_TESTDATA, else
# $HOME/scancraft-testdata; each set ends up in DIR/<set>. A set already there with the manifest's
# SHA-256 is not downloaded again. A download is checked against the SHA-256 before it is
# unpacked, and only a complete, checked set is renamed into place, so an interrupted or failed
# run never leaves a folder that looks complete. Works with bash 3.2 or later (Linux, macOS, Git
# Bash on Windows); needs curl or wget, sha256sum or shasum, and tar.
set -euo pipefail

repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
manifest="$repo/testdata/sets.txt"
marker_name=".fetched-sha256"

die() {
    echo "fetch.sh: $*" >&2
    exit 1
}

usage() {
    sed -n '2,11s/^# \{0,1\}//p' "${BASH_SOURCE[0]}"
}

dest="${SCANCRAFT_TESTDATA:-${HOME:?HOME is not set}/scancraft-testdata}"
list_only=0
wanted=()
while [ $# -gt 0 ]; do
    case "$1" in
        --dest) [ $# -ge 2 ] || die "--dest needs a folder"; dest="$2"; shift 2 ;;
        --dest=*) dest="${1#--dest=}"; shift ;;
        --list) list_only=1; shift ;;
        -h | --help) usage; exit 0 ;;
        -*) die "unknown option $1 (see --help)" ;;
        *) wanted+=("$1"); shift ;;
    esac
done
[ -n "$dest" ] || die "the destination folder is empty"

# The manifest: name, SHA-256, size in bytes, URL per line; blank lines and # comments skipped.
[ -f "$manifest" ] || die "manifest not found: $manifest"
names=() hashes=() sizes=() urls=()
while read -r name hash size url extra || [ -n "${name:-}" ]; do
    # In a CRLF manifest (Windows checkout or editor) the CR sits on the line's last field.
    name="${name%$'\r'}" hash="${hash%$'\r'}" size="${size%$'\r'}" url="${url%$'\r'}" extra="${extra%$'\r'}"
    case "${name:-#}" in "#"*) continue ;; esac
    case "$name" in *[!A-Za-z0-9._-]*) hash="bad" ;; esac
    case "$hash" in *[!0-9a-f]* | "") hash="bad" ;; esac
    [ ${#hash} -eq 64 ] && [ -n "$url" ] && [ -z "${extra:-}" ] && [ -n "${size##*[!0-9]*}" ] ||
        die "bad manifest line for '$name' in $manifest (expected: name sha256 bytes url)"
    names+=("$name") hashes+=("$hash") sizes+=("$size") urls+=("$url")
done < "$manifest"
[ ${#names[@]} -gt 0 ] || die "no sets in $manifest"

# Index of a set in the manifest, or nothing.
find_set() {
    local i
    for i in "${!names[@]}"; do
        if [ "${names[$i]}" = "$1" ]; then
            echo "$i"
            return
        fi
    done
}

selected=()
if [ ${#wanted[@]} -eq 0 ]; then
    selected=("${!names[@]}")
else
    for set in "${wanted[@]}"; do
        i=$(find_set "$set")
        [ -n "$i" ] || die "unknown set '$set' (known: ${names[*]})"
        selected+=("$i")
    done
fi

sha256_of() { # file (read from stdin: sha256sum escapes some file names in its output)
    if command -v sha256sum > /dev/null 2>&1; then
        sha256sum < "$1" | cut -d' ' -f1
    else
        shasum -a 256 < "$1" | cut -d' ' -f1
    fi
}

download() { # url file
    if command -v curl > /dev/null 2>&1; then
        if [ -t 2 ]; then
            curl -fL --retry 3 --progress-bar -o "$2" "$1"
        else
            curl -fL --retry 3 -sS -o "$2" "$1"
        fi
    else
        wget --tries=3 -q -O "$2" "$1"
    fi
}

# The path to show for a folder: on Windows (Git Bash) the form Windows programs read (E:/...).
shown() {
    if command -v cygpath > /dev/null 2>&1; then cygpath -m "$1"; else echo "$1"; fi
}

mb() { # bytes -> "46.5 MB"
    echo "$(($1 / 1000000)).$(($1 % 1000000 / 100000)) MB"
}

state_of() { # index -> fetched / not fetched / different (something else is in its place)
    local folder="$dest/${names[$1]}"
    if [ -f "$folder/$marker_name" ] && [ "$(cat "$folder/$marker_name")" = "${hashes[$1]}" ]; then
        echo "fetched"
    elif [ -e "$folder" ]; then
        echo "different"
    else
        echo "not fetched"
    fi
}

if [ "$list_only" -eq 1 ]; then
    echo "Sets in $(shown "$manifest") (destination $(shown "$dest")):"
    for i in "${selected[@]}"; do
        printf '  %-16s %8s  %-11s  %s\n' "${names[$i]}" "$(mb "${sizes[$i]}")" "$(state_of "$i")" "${urls[$i]}"
    done
    exit 0
fi

# Leftovers of the set being fetched; removed again on any exit.
partial="" tmp=""
cleanup() {
    [ -z "$partial" ] || rm -f "$partial"
    [ -z "$tmp" ] || rm -rf "$tmp"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

command -v curl > /dev/null 2>&1 || command -v wget > /dev/null 2>&1 || die "needs curl or wget"
command -v sha256sum > /dev/null 2>&1 || command -v shasum > /dev/null 2>&1 || die "needs sha256sum or shasum"
command -v tar > /dev/null 2>&1 || die "needs tar"
mkdir -p "$dest"
dest=$(cd "$dest" && pwd) # absolute: tests run in their crate's folder
for i in "${selected[@]}"; do
    name="${names[$i]}" hash="${hashes[$i]}" size="${sizes[$i]}" url="${urls[$i]}"
    folder="$dest/$name"
    case "$(state_of "$i")" in
        fetched)
            echo "$name: already fetched in $(shown "$folder")"
            continue
            ;;
        different)
            die "$(shown "$folder") exists but is not $name with SHA-256 $hash; move or delete it and run again"
            ;;
    esac

    # Leftovers of an interrupted run (they never look like a set: dot names).
    rm -rf "$dest/.$name.tar.gz.part" "$dest/.$name.tmp."*
    partial="$dest/.$name.tar.gz.part"
    echo "$name: downloading $url ($(mb "$size"))"
    download "$url" "$partial" || die "download of $name failed: $url"

    got_size=$(( $(wc -c < "$partial") ))
    got_hash=$(sha256_of "$partial")
    if [ "$got_size" != "$size" ] || [ "$got_hash" != "$hash" ]; then
        rm -f "$partial"
        die "$name: the download does not match the manifest and was deleted
  expected SHA-256 $hash, $size bytes
  got      SHA-256 $got_hash, $got_size bytes
  from $url"
    fi

    # Unpack beside the destination and rename into place. The archive is passed as a relative
    # path: GNU tar reads "E:/..." as a remote host, and BSD tar has no --force-local.
    tmp=$(mktemp -d "$dest/.$name.tmp.XXXXXX")
    (cd "$tmp" && tar -xzf "../.$name.tar.gz.part") || die "$name: unpacking failed"
    [ -d "$tmp/$name" ] || die "$name: the archive has no top folder '$name'"
    echo "$hash" > "$tmp/$name/$marker_name"
    mv "$tmp/$name" "$folder"
    rm -rf "$tmp" "$partial"
    tmp="" partial=""
    echo "$name: unpacked into $(shown "$folder")"
done

echo
for i in "${selected[@]}"; do
    name="${names[$i]}"
    echo "$name: $(shown "$dest/$name")"
    case "$name" in
        revo-shell-v*) echo "SCANCRAFT_ALIGN_DATA=$(shown "$dest/$name")/list.txt" ;;
    esac
done
