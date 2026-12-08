#!/usr/bin/env bash
# FETCH THE DLSS SDK (ADR-0665): NVIDIA's upscaler, downloaded at a pinned tag into third_party/dlss/, which git
# ignores. Nothing from the SDK is ever committed: its licence (NVIDIA RTX SDKs License, LICENSE.txt, clause 4e) forbids
# making it subject to an open-source licence, and this repository is public under MIT.
#
# Fetched: the headers (include/, all of them: the helpers include one another), the static loader
# (lib/Linux_x86_64/libnvsdk_ngx.a), the release runtime of the upscaler only (lib/Linux_x86_64/rel/
# libnvidia-ngx-dlss.so.<ver>; not dlssd, ray reconstruction, nor dlssg, frame generation) and the licence. Each file
# is checked against the sha256 pinned below.
#
# Without the folder the build is exactly as before (FSR 2 only). With it, re-run cmake: CMake sees the folder,
# defines RT_HAVE_DLSS and copies the runtime beside the viewer.
#
#   tools/fetch_dlss.sh          # fetch (skips files already present and correct)
#   tools/fetch_dlss.sh --force  # fetch again
set -euo pipefail

TAG=v310.9.16
VER=310.9.16
BASE="https://raw.githubusercontent.com/NVIDIA/DLSS/${TAG}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
DEST="${ROOT}/third_party/dlss"
FORCE=0
[[ "${1:-}" == "--force" ]] && FORCE=1

# every file fetched and its sha256, pinned at ${TAG} (sha256sum's own format: the hash, two spaces, the path)
MANIFEST=$(cat <<'SUMS'
d4216e39ebef5f9b50a6712ebb37beeb5379862a67733a9999c651f21592aaf0  LICENSE.txt
2e97fe1595b1334f71b51724f2cb67496e8c296a7a2eec5606da53055882e716  include/nvsdk_ngx_defs_dlssd.h
c29765ab9e0125f9d724ae9811cc2abe03738d17486ec8eee80d78a1504549e1  include/nvsdk_ngx_defs_dlssg.h
ea23f33497cd274860d1c25a97644fce807dcb0037c594547203343103fad03e  include/nvsdk_ngx_defs.h
0a24d0861ace7d6b9362a67b7f08bea1b33ea123c5ce730b19133de8a891d031  include/nvsdk_ngx_defs_vk.h
dc38e7467cf415379c9d12ae1b6e4a494c453ed92720fb53e92aecb523e7b848  include/nvsdk_ngx.h
f2851a76107bdf4fbcb7b261f3c35573c312d8ecb4bc18fb02d9e2cec7705042  include/nvsdk_ngx_helpers_cuda.h
ec75224f36ed6580baaf250fa83620405ad81a1d98c2c436654a0c9cf6a6b8ba  include/nvsdk_ngx_helpers_d3d.h
7e35cde214d905346a487b9a28c05d35e1c55b480e237fe3de69580a7e332730  include/nvsdk_ngx_helpers_dlssd_cuda.h
6df9d02c6f47feee3afc8d12340a9f554a7ddce4ddacb1b6a13a42b26c2c6293  include/nvsdk_ngx_helpers_dlssd_d3d.h
a25fdda925b479dfe869593aeba311ef08793da54e0391f2fe2fe756cbef5532  include/nvsdk_ngx_helpers_dlssd.h
11df8fbda532a97fe867c8ef2b40058b49b7898183710f3468e55b1eedb8f40b  include/nvsdk_ngx_helpers_dlssd_vk.h
6335ebcb95de39a361e87fe0257d6ce0723e5d8deaa15db3b35afacf2b3f4220  include/nvsdk_ngx_helpers_dlssg_d3d.h
6881d21419c40c78ec948b326902ece09fc112b0223144d51c4905f3fced7a1f  include/nvsdk_ngx_helpers_dlssg.h
b371d90b9f4372b9a415e68a0afbdc2f31b7b552e219a9637d848749bc965316  include/nvsdk_ngx_helpers_dlssg_vk.h
5bcbadfe7478b802cf6d3aca4dc5ddd7d0889b99726e69c63f9e9bd555f44471  include/nvsdk_ngx_helpers.h
c192bff72138f12f770db48e12c1d8f712dfc81ea0e8e055ebb27d8dd1b31623  include/nvsdk_ngx_helpers_vk.h
abdf5f66a692620538357d29fdf78e3e2a677ee8140b7a638962ecb766585e75  include/nvsdk_ngx_loader.h
d41e3ba8f1d72583b55273092c99bf426dc4a0d46de827229e25d5b1325a370e  include/nvsdk_ngx_params_dlssd.h
c24fa5aa68ffa2808c828b75cfa32843f1606f80a145f84055ac450d7e6c74ad  include/nvsdk_ngx_params_dlssg.h
943bc8cc5cdae03b6303016fbad3183636f2335ae27a2d18776798c3b4efabbc  include/nvsdk_ngx_params.h
38413c3338b0aea0202c07da95d426bfee7080a42913823fa2d9dd585b087b53  include/nvsdk_ngx_standalone_common.h
b23436ed5040051ac8e81554c9af080f2463c941435bbc3b82222e5431a09499  include/nvsdk_ngx_standalone_cuda.h
2d364ce7132881eb669e9498fd570d74cba563b1fbebc82c235f8e1ad2dd8b6d  include/nvsdk_ngx_vk.h
d3c50bb0d9624fc35e502a8e929b8fc1e2b505017ebdb84c0d5b627e11a235df  lib/Linux_x86_64/libnvsdk_ngx.a
30982c937afed85c96b8d313323de9a650a2eec6de1bb0f714b21750f4ce98f6  lib/Linux_x86_64/rel/libnvidia-ngx-dlss.so.310.9.16
SUMS
)

mkdir -p "${DEST}"
while read -r want path; do
  [[ -z "${path}" ]] && continue
  out="${DEST}/${path}"
  if [[ ${FORCE} == 0 && -f "${out}" ]] && echo "${want}  ${out}" | sha256sum -c --quiet - 2>/dev/null; then
    continue
  fi
  mkdir -p "$(dirname "${out}")"
  echo "fetch_dlss: ${path}"
  curl -fsSL --retry 3 -o "${out}.part" "${BASE}/${path}"
  if ! echo "${want}  ${out}.part" | sha256sum -c --quiet -; then
    echo "fetch_dlss: ${path}: checksum mismatch (the pinned ${TAG} changed?)" >&2
    rm -f "${out}.part"
    exit 1
  fi
  mv "${out}.part" "${out}"
done <<< "${MANIFEST}"
echo "${TAG}" > "${DEST}/TAG"
echo "fetch_dlss: the DLSS SDK ${TAG} is in third_party/dlss/ (ignored by git). Re-run cmake to build with it."
echo "fetch_dlss: its licence is third_party/dlss/LICENSE.txt; see ADR-0665 for what it allows."
