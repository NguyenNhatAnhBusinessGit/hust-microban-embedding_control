#!/bin/bash
# Finder opens this file in Terminal. Keep diagnostics visible on failure.
set -eu
cd -- "$(dirname -- "$0")"
unset PYTHONHOME PYTHONPATH
on_exit() {
    if [ "$?" -ne 0 ] && [ -t 0 ]; then
        read -r -p "Start failed. Check the message above. Press Return to exit." _ || true
    fi
}
trap on_exit EXIT

if ! /usr/bin/xcrun --find otool >/dev/null 2>&1; then
    echo "MuJoCo needs Apple's command line tools. Run xcode-select --install in Terminal,"
    echo "finish the Apple installer, then double-click this file again."
    exit 1
fi

if [ ! -x .venv/bin/python ]; then
    if [ -e .venv ]; then
        echo "This .venv is incomplete or from another system. Rename it and try again."
        exit 1
    fi
    echo "Creating a local Python 3.13 environment..."
    if command -v python3.13 >/dev/null; then
        python3.13 -m venv .venv
    else
        echo "Getting the verified uv helper to locate or download Python 3.13..."
        case "$(uname -m)" in
            arm64)
                url='https://files.pythonhosted.org/packages/4f/b6/53273f03693939d28b735d44d37dadd578187efefab8f91e1b3fdfb5dbfe/uv-0.14.0-py3-none-macosx_11_0_arm64.whl'
                sha='facb765f1064d5831935155ff350e181a691aeb57671edac3df03e4fc19c43ee' ;;
            x86_64)
                url='https://files.pythonhosted.org/packages/cc/44/25800c67dc2bfc113b878c51d46efb9de2db785315106197530caa393fdf/uv-0.14.0-py3-none-macosx_10_12_x86_64.whl'
                sha='278b26679b8213678e50c675d44fe374086ae4451c10503021fba1745af1317f' ;;
            *) echo "Expected an Apple silicon or Intel Mac."; exit 1 ;;
        esac
        mkdir -p .local
        wheel=.local/uv-0.14.0-mac.whl
        curl --fail --show-error --location --retry 2 --proto '=https' -o "$wheel" "$url"
        printf '%s  %s\n' "$sha" "$wheel" | shasum -a 256 -c -
        unzip -p "$wheel" uv-0.14.0.data/scripts/uv > .local/uv
        chmod 700 .local/uv
        UV_PYTHON_INSTALL_DIR="$PWD/.local/python" .local/uv venv --no-config --python 3.13 --seed .venv
    fi
fi
.venv/bin/python tools/desktop.py "$@"
