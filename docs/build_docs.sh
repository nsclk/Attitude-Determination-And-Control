#!/usr/bin/env bash
set -euo pipefail

# Ensure TeX Live binaries are on PATH (macOS BasicTeX / MacTeX)
if [ -d "/Library/TeX/texbin" ]; then
  export PATH="/Library/TeX/texbin:${PATH}"
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PAPER_DIR="${SCRIPT_DIR}/paper"
SLIDES_DIR="${SCRIPT_DIR}/slides"

BUILD_PAPER=1
BUILD_SLIDES=1

if [ "${1:-}" = "--paper" ]; then
  BUILD_SLIDES=0
elif [ "${1:-}" = "--slides" ]; then
  BUILD_PAPER=0
elif [ -n "${1:-}" ] && [ "${1:-}" != "--all" ]; then
  echo "Usage: $0 [--all | --paper | --slides]" >&2
  exit 1
fi

command -v pdflatex >/dev/null 2>&1 || {
  echo "ERROR: pdflatex not found (checked /Library/TeX/texbin and PATH)." >&2
  exit 1
}

if [ "${BUILD_PAPER}" -eq 1 ]; then
  echo "==> Building IEEE Conference Paper (docs/paper/cubesat_adcs_ieee.pdf)..."
  if [ ! -f "${PAPER_DIR}/cubesat_adcs_ieee.tex" ]; then
    echo "ERROR: ${PAPER_DIR}/cubesat_adcs_ieee.tex not found." >&2
    exit 1
  fi
  (
    cd "${PAPER_DIR}"
    pdflatex -interaction=nonstopmode -halt-on-error cubesat_adcs_ieee.tex >/dev/null
    bibtex cubesat_adcs_ieee
    pdflatex -interaction=nonstopmode -halt-on-error cubesat_adcs_ieee.tex >/dev/null
    pdflatex -interaction=nonstopmode -halt-on-error cubesat_adcs_ieee.tex >/dev/null
  )
  echo "    [OK] ${PAPER_DIR}/cubesat_adcs_ieee.pdf"
fi

if [ "${BUILD_SLIDES}" -eq 1 ]; then
  echo "==> Building 16:9 Beamer Presentation (docs/slides/cubesat_adcs_slides.pdf)..."
  if [ ! -f "${SLIDES_DIR}/cubesat_adcs_slides.tex" ]; then
    echo "ERROR: ${SLIDES_DIR}/cubesat_adcs_slides.tex not found." >&2
    exit 1
  fi
  (
    cd "${SLIDES_DIR}"
    pdflatex -interaction=nonstopmode -halt-on-error cubesat_adcs_slides.tex >/dev/null
    pdflatex -interaction=nonstopmode -halt-on-error cubesat_adcs_slides.tex >/dev/null
  )
  echo "    [OK] ${SLIDES_DIR}/cubesat_adcs_slides.pdf"
fi

echo "==> Build summary:"
for pdf in "${PAPER_DIR}/cubesat_adcs_ieee.pdf" "${SLIDES_DIR}/cubesat_adcs_slides.pdf"; do
  if [ -f "${pdf}" ]; then
    size=$(ls -lh "${pdf}" | awk '{print $5}')
    if command -v pdfinfo >/dev/null 2>&1; then
      pages=$(pdfinfo "${pdf}" | awk '/^Pages:/ {print $2}')
      echo "    ${pdf} (${pages} pages, ${size})"
    else
      echo "    ${pdf} (${size})"
    fi
  fi
done
