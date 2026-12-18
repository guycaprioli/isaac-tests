# Opt-in environment for Isaac Sim runs on this machine. Source it after activating the
# Isaac venv; it is NOT part of the venv activation on purpose, so a plain run still shows
# the stock behaviour.
#
#   source ~/env_isaacsim/bin/activate && source scripts/isaac-env.sh
#
# What it does: puts ~/opt/libxml2-compat/lib (libxml2.so.2 + ICU 74, built by
# scripts/libxml2-compat-setup.sh) on LD_LIBRARY_PATH so omni.kit.asset_converter and
# omni.kit.tool.asset_importer load on Ubuntu 26.04. Nothing else in the process looks for
# libxml2.so.2 or libicu*.so.74, so no other library is redirected (checked with readelf
# over every .so in the Isaac tree; see results/area-9-machine.md).
_compat="${LIBXML2_COMPAT:-$HOME/opt/libxml2-compat/lib}"
if [ -f "$_compat/libxml2.so.2" ]; then
  case ":${LD_LIBRARY_PATH:-}:" in
    *":$_compat:"*) ;;
    *) export LD_LIBRARY_PATH="$_compat${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" ;;
  esac
  export ISAAC_ENV_LIBXML2=1
else
  echo "isaac-env.sh: $_compat/libxml2.so.2 not found; run scripts/libxml2-compat-setup.sh" >&2
fi
unset _compat
