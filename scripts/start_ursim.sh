#!/bin/bash

# copyright 2022 Universal Robots A/S
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the {copyright_holder} nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

PERSISTENT_BASE="${HOME}/.ursim"
URCAP_VERSION="latest"
IP_ADDRESS="192.168.56.101"
HOST_NETWORK_ADDRESS="127.0.0.1"
PORT_FORWARDING_WITH_DASHBOARD="-p 30001-30004:30001-30004 -p 29999:29999 -p 127.0.0.1:5900:5900 -p 127.0.0.1:6080:6080"
PORT_FORWARDING_WITHOUT_DASHBOARD="-p 30001-30004:30001-30004 -p 127.0.0.1:8000:80"
CONTAINER_NAME="ursim"
TEST_RUN=false

help()
{
  # Display Help
  echo "Starts URSim inside a docker container"
  echo
  echo "Syntax: `basename "$0"` [-m|s|h]"
  echo "options:"
  echo "    -m <model>     Robot model. One of [ur3, ur3e, ur5, ur5e, ur7e, ur8long, ur10e, ur12e, ur16e, ur15, ur18, ur20, ur30, ur10g-1750, ur17g-1300, ur18g-950].
                   The short names ur10g, ur17g and ur18g are also accepted. Defaults to ur5e."
  echo "    -v <version>   URSim version that should be used.
                   See https://hub.docker.com/r/universalrobots/ursim_e-series/tags
                   for available versions. Defaults to 'latest'"
  echo "    -p <folder>    Location from which programs are read / to which programs are written.
                   If not specified, will fallback to ${PERSISTENT_BASE}/${ROBOT_SERIES}/${ROBOT_MODEL}/programs"
  echo "    -c <folder>    Location of the citadelDB to mount into the URSim container.
                   Only used for PolyScope X. Enables persisting settings such as
                   remote-control mode across container restarts.
                   If not specified, no citadelDB volume is mounted."
  echo "    -u <folder>    Location from which URCaps are read / to which URCaps are written.
                   If not specified, will fallback to ${PERSISTENT_BASE}/${ROBOT_SERIES}/urcaps"
  echo "    -n             Name of the docker container. Defaults to '$CONTAINER_NAME'"
  echo "    -r <registry>  Registry prefix replacing 'universalrobots', giving
                   <registry>/ursim_<series>:<version>. A trailing slash is stripped.
                   Defaults to 'universalrobots'."
  echo "    -I <image>     Image used as-is, for example registry.example.com/robots/custom-ursim:latest.
                   -m and -v still select the series, validation, mounts and environment.
                   Takes precedence over -r."
  echo "    -i             IP address the container should get. Defaults to $IP_ADDRESS"
  echo "    -H             Use the host network (docker run --net host) instead of ursim_net.
                   The robot is then reachable at $HOST_NETWORK_ADDRESS and can connect back
                   to servers on the host, e.g. on Docker Desktop / macOS. Cannot be
                   combined with -i, and -f is ignored. Docker Desktop needs host
                   networking enabled in its settings. URSim's ports must be free on the host."
  echo "    -d             Detached mode - start in background"
  echo "    -f             Specify port forwarding to use. Defaults to
                     - '$PORT_FORWARDING_WITH_DASHBOARD' (CB3 and PolyScope 5)
                     - '$PORT_FORWARDING_WITHOUT_DASHBOARD' (PolyScope X).
                   Set to \"DISABLED\" to disable port forwarding."
  echo "    -a <args>      Extra docker run options, split on whitespace. For example
                   \"-v /tmp/data:/data -e FOO=bar\". Appended before the image name."
  echo "    -e <KEY=VALUE> Extra environment variable forwarded to the container.
                   Repeat to set more than one. Example:
                     -e CB_TYPE=CB7 -e TF_TYPE_CONTROLLER=TF_V2"
  echo "    -h             Print this Help."
  echo
}

ROBOT_MODEL=""
ROBOT_SERIES=""
URSIM_VERSION=latest
IMAGE_REGISTRY="universalrobots"
IMAGE_OVERRIDE=""
REGISTRY_GIVEN=false
# Tag requested with -r, captured before inspection rewrites URSIM_VERSION.
SELECTED_IMAGE=""
PORT_FORWARDING=""
DOCKER_ARGS=""
PROGRAM_STORAGE_ARG=""
CITADEL_DB_STORAGE_ARG=""
URCAP_STORAGE_ARG=""
DETACHED=false
HOST_NETWORK=false
IP_GIVEN=false
# KEY=VALUE pairs forwarded to the container with docker -e. Filled by -e.
EXTRA_DOCKER_ENV=()

verlte()
{
  [  "$1" = $(printf  "$1\n$2" | sort -V | head -n1) ]
}

# Infer the robot series from a model name, e.g. ur3 -> cb3, ur5e -> e-series
# For Robots potentially bein e-series or polyscopex, this defaults to e-series
# $1 robot model e.g. ur5e
# sets ROBOT_SERIES
get_series_from_model()
{
  local robot_model=$1
  case $robot_model in
    ur3|ur5|ur10)
      ROBOT_SERIES=cb3
      ;;
    ur3e|ur5e|ur7e|ur10e|ur12e|ur16e)
      ROBOT_SERIES=e-series
      ;;
    ur8long|ur15|ur18|ur20|ur30)
      ROBOT_SERIES=e-series
      ;;
    ur10g-1750|ur17g-1300|ur18g-950)
      ROBOT_SERIES=polyscopex
      ;;
    *)
      echo "Not a valid robot model: $robot_model"
      exit 1
      ;;
  esac
}

# Infer the robot series based on the URSim version
# uses $URSIM_VERSION
# sets ROBOT_SERIES
get_series_from_version()
{
  if [[ "$URSIM_VERSION" == "latest" ]]; then
    ROBOT_SERIES=e-series && return
  else
    verlte "10.0.0" "$URSIM_VERSION" && verlte "$URSIM_VERSION" "11.0.0" && ROBOT_SERIES=polyscopex && return
    verlte "5.0.0" "$URSIM_VERSION" && verlte "$URSIM_VERSION" "6.0.0" && ROBOT_SERIES=e-series && return
    verlte "3.0.0" "$URSIM_VERSION" && verlte "$URSIM_VERSION" "4.0.0" && ROBOT_SERIES=cb3 && return
  fi
  # If nothing above matched
  echo "URSim version $URSIM_VERSION is not supported"
  exit 1
}

# Bring the model into a format that is used internally by URSim
# $1 robot model e.g. ur5e
# $2 robot series e.g. e-series
# sets ROBOT_MODEL
strip_robot_model()
{
  local robot_model=$1
  local robot_series=$2
  if [[ "$robot_model" = @(ur10g-1750|ur17g-1300|ur18g-950) ]]; then
    # URSim expects the series letter to stay lowercase: UR10g-1750, UR17g-1300, UR18g-950.
    ROBOT_MODEL="UR${robot_model:2}"
  elif [[ "$robot_series" == "cb3" ]]; then
    ROBOT_MODEL=${robot_model^^}
  else
    ROBOT_MODEL=${robot_model^^}
    # UR8LONG, UR15, UR18, UR20 and UR30 need no further adjustment
    if [[ "$robot_model" = @(ur3e|ur5e|ur10e|ur16e) ]]; then
      ROBOT_MODEL=$(echo "${ROBOT_MODEL:0:$((${#ROBOT_MODEL}-1))}")
    elif [[ "$robot_model" = @(ur7e|ur12e) ]]; then
      # PolyScope X uses UR7e and UR12e, but PolyScope 5 uses UR7 and UR12. So we
      # need to strip the "e" for PolyScope 5
      if [[ "$robot_series" == "polyscopex" ]]; then
        ROBOT_MODEL=$(echo "${ROBOT_MODEL:0:$((${#ROBOT_MODEL}-1))}e")
      else
        ROBOT_MODEL=$(echo "${ROBOT_MODEL:0:$((${#ROBOT_MODEL}-1))}")
      fi
    fi
  fi
}

# Make sure that all parameters match together. This checks
# - URSIM_VERSION
# - ROBOT_MODEL
# - ROBOT_SERIES
validate_parameters()
{
  local MIN_CB3="3.14.3"
  local MIN_E_SERIES="5.9.4"
  local MIN_UR15="5.22.0"
  local MIN_UR15_X="10.8.0"
  local MIN_POLYSCOPE_X="10.7.0"
  local MIN_UR20="5.14.0"
  local MIN_UR30="5.15.0"
  local MIN_UR7e="5.22.0" # and UR12e
  local MIN_UR7e_X="10.9.0" # and UR12e
  local MIN_UR8LONG="5.23.0" # and UR18
  local MIN_UR8LONG_X="10.11.0" # and UR18
  local MIN_G_SERIES="10.15.0"

  local URSIM_VERSION_CHECK="$URSIM_VERSION"
  if [[ "$URSIM_VERSION" == "latest" ]]; then
    if [[ "$ROBOT_SERIES" == "cb3" ]]; then
      URSIM_VERSION_CHECK="$MIN_CB3"
    elif [[ "$ROBOT_SERIES" == "e-series" ]]; then
      URSIM_VERSION_CHECK="$MIN_UR15"
    elif [[ "$ROBOT_SERIES" == "polyscopex" ]]; then
      if [[ $ROBOT_MODEL == @(ur10g-1750|ur17g-1300|ur18g-950) ]]; then
        URSIM_VERSION_CHECK="$MIN_G_SERIES"
      else
        URSIM_VERSION_CHECK="$MIN_UR15_X"
      fi
    fi
  fi

  if ! [[ "$URSIM_VERSION_CHECK" =~ [0-9]+\.[0-9]+\.[0-9]+ ]]; then
    echo "Invalid URSim version given. Must be in the format X.Y.Z. Given: $URSIM_VERSION_CHECK"
    exit 1
  fi

  local MIN_VERSION="0.0"

  case $ROBOT_SERIES in
    cb3)
      MIN_VERSION=$MIN_CB3
      if [[ $ROBOT_MODEL != @(ur3|ur5|ur10) ]]; then
        echo "$ROBOT_MODEL is no valid CB3 model!" && exit 1
      fi
      verlte "4.0.0" "$URSIM_VERSION_CHECK" && echo "$URSIM_VERSION_CHECK is no valid CB3 version!" && exit 1
      verlte "$MIN_CB3" "$URSIM_VERSION_CHECK" && return 0
      ;;
    e-series)
      if [[ $ROBOT_MODEL != @(ur3e|ur5e|ur7e|ur8long|ur10e|ur12e|ur16e|ur15|ur18|ur20|ur30) ]]; then
        echo "$ROBOT_MODEL is no valid e-series model!" && exit 1
      fi
      if [[ $ROBOT_MODEL == "ur15" ]]; then
          MIN_VERSION=$MIN_UR15
      elif [[ $ROBOT_MODEL == "ur20" ]]; then
          MIN_VERSION=$MIN_UR20
      elif [[ $ROBOT_MODEL == "ur30" ]]; then
          MIN_VERSION=$MIN_UR30
      elif [[ $ROBOT_MODEL == "ur7e" || $ROBOT_MODEL == "ur12e" ]]; then
          MIN_VERSION=$MIN_UR7e
      elif [[ $ROBOT_MODEL == "ur8long" || $ROBOT_MODEL == "ur18" ]]; then
          MIN_VERSION=$MIN_UR8LONG
      else
          MIN_VERSION=$MIN_E_SERIES
      fi
      ;;
    polyscopex)
      if ! verlte "$MIN_POLYSCOPE_X" "$URSIM_VERSION_CHECK"; then
        echo "PolyscopeX is only supported from version $MIN_POLYSCOPE_X onwards"
        exit 1
      fi
      if [[ $ROBOT_MODEL != @(ur3e|ur5e|ur7e|ur8long|ur10e|ur12e|ur16e|ur15|ur18|ur20|ur30|ur10g-1750|ur17g-1300|ur18g-950) ]]; then
        echo "$ROBOT_MODEL is no valid PolyscopeX model!" && exit 1
      elif [[ $ROBOT_MODEL == @(ur10g-1750|ur17g-1300|ur18g-950) ]]; then
          MIN_VERSION=$MIN_G_SERIES
      elif [[ $ROBOT_MODEL == "ur7e" || $ROBOT_MODEL == "ur12e" ]]; then
          MIN_VERSION=$MIN_UR7e_X
      elif [[ $ROBOT_MODEL == "ur8long" || $ROBOT_MODEL == "ur18" ]]; then
          MIN_VERSION=$MIN_UR8LONG_X
      elif [[ $ROBOT_MODEL == "ur15" ]]; then
          MIN_VERSION=$MIN_UR15_X
      else
        MIN_VERSION=$MIN_POLYSCOPE_X
      fi
      ;;
  esac

  # "latest" stands in for an image whose real version is unknown. Raise that
  # stand-in to the model's own minimum so a newer model is not rejected by an
  # older series floor.
  if [[ "$URSIM_VERSION" == "latest" ]] && ! verlte "$MIN_VERSION" "$URSIM_VERSION_CHECK"; then
    URSIM_VERSION_CHECK="$MIN_VERSION"
  fi

  verlte "$MIN_VERSION" "$URSIM_VERSION_CHECK" && return 0

  echo "Illegal version given. For $ROBOT_SERIES $ROBOT_MODEL the software version must be greater or equal to $MIN_VERSION. Given version: $URSIM_VERSION."
  exit 1
}

# Query the published host endpoint for a container port via `docker port`.
# Echoes HOST:PORT suitable for access URLs. Wildcard binds (0.0.0.0 / [::]) are
# reported as localhost; other bind addresses are preserved (IPv6 keeps brackets).
# Only TCP mappings are considered. Returns 0 on success, 1 if not published.
get_forwarded_access_endpoint()
{
  local container_port=$1
  local docker_output host_port_line bind_addr host_port access_host

  if ! docker_output=$(docker port "$CONTAINER_NAME" "${container_port}/tcp" 2>/dev/null); then
    return 1
  fi
  [[ -z "$docker_output" ]] && return 1

  # Prefer an IPv4 mapping when Docker lists both address families.
  host_port_line=$(echo "$docker_output" | grep -E '^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+:[0-9]+$' | head -n1)
  if [[ -z "$host_port_line" ]]; then
    host_port_line=$(echo "$docker_output" | head -n1)
  fi

  if [[ "$host_port_line" =~ ^\[([^\]]+)\]:([0-9]+)$ ]]; then
    bind_addr="[${BASH_REMATCH[1]}]"
    host_port="${BASH_REMATCH[2]}"
  elif [[ "$host_port_line" =~ ^([^:]+):([0-9]+)$ ]]; then
    bind_addr="${BASH_REMATCH[1]}"
    host_port="${BASH_REMATCH[2]}"
  else
    return 1
  fi

  if [[ "$bind_addr" == "0.0.0.0" || "$bind_addr" == "[::]" ]]; then
    access_host="localhost"
  else
    access_host="$bind_addr"
  fi
  echo "${access_host}:${host_port}"
  return 0
}

post_setup_cb3()
{
  echo "Docker URSim is running"
  if [[ "$HOST_NETWORK" == true ]]; then
    echo -e "\nURSim uses the host network. To access PolyScope, open the following URL in a web browser."
    printf "\n\n\thttp://%s:6080/vnc.html\n\n" "$HOST_NETWORK_ADDRESS"
    printf "\tor connect with a VNC client to %s:5900\n\n" "$HOST_NETWORK_ADDRESS"
    return 0
  fi
  echo -e "\nTo access PolyScope, open the following URL in a web browser."
  printf "\n\n\thttp://%s:6080/vnc.html\n\n" "$IP_ADDRESS"
  printf "\tor connect with a VNC client to %s:5900\n\n" "$IP_ADDRESS"

  local web_endpoint vnc_endpoint
  web_endpoint=$(get_forwarded_access_endpoint 6080) || web_endpoint=""
  vnc_endpoint=$(get_forwarded_access_endpoint 5900) || vnc_endpoint=""

  echo "NOTE: The container-IP access will only work when the browser can reach Docker's bridge network. This is typically not the case when using Docker Desktop."
  if [[ -n "$web_endpoint" || -n "$vnc_endpoint" ]]; then
    echo "The published VNC endpoints are shown below. If you want to have the robot interface accessible from a remote client, override -f to bind the GUI ports (6080 and 5900) to a reachable interface."
  fi

  if [[ -n "$web_endpoint" ]]; then
    printf "\n\tAccess VNC web: http://%s/vnc.html" "$web_endpoint"
  fi
  if [[ -n "$vnc_endpoint" ]]; then
    printf "\n\tAccess via VNC client: %s" "$vnc_endpoint"
  fi
  printf "\n\n"
}
post_setup_e-series()
{
  post_setup_cb3
}

get_effective_url()
{
  curl -Ls -o /dev/null -w %\{url_effective\} "$1"
}

get_version_from_release_url()
{
  echo "$effective_url" | grep -oP '\d+\.\d+\.\d+' | head -n 1
}

# Get the latest tag from a GitHub release page. Provide a link to its latest release e.g.
# https://github.com/UniversalRobots/Universal_Robots_ExternalControl_URCapX/releases/latest
get_latest_release_tag()
{
  effective_url=$(get_effective_url "$1")
  get_version_from_release_url "$effective_url"
}

# Get the URCAPX download URL for a given version
#
# Specify the desired version or "latest" as the first argument
# 
# sets URCAPX_VERSION
# sets URCAPX_DOWNLOAD_URL
get_download_url_urcapx()
{
  release_url="https://github.com/UniversalRobots/Universal_Robots_ExternalControl_URCapX/releases/$1"
  URCAPX_VERSION=$(get_latest_release_tag "$release_url")
  URCAPX_DOWNLOAD_URL="https://github.com/UniversalRobots/Universal_Robots_ExternalControl_URCapX/releases/download/$URCAPX_VERSION/external-control-$URCAPX_VERSION.urcapx"
}

# Get the URCAPX download URL for a given version
#
# Specify the desired version or "latest" as the first argument
#
# sets URCAPX_VERSION
# sets URCAPX_DOWNLOAD_URL
get_download_url_urcap()
{
  release_url="https://github.com/UniversalRobots/Universal_Robots_ExternalControl_URCap/releases/$1"
  URCAP_VERSION=$(get_latest_release_tag "$release_url")
  URCAP_DOWNLOAD_URL="https://github.com/UniversalRobots/Universal_Robots_ExternalControl_URCap/releases/download/v$URCAP_VERSION/externalcontrol-$URCAP_VERSION.jar"
}

# Prompt the user whether an already-installed External Control URCap should be
# replaced by a newer version. If no answer is given within URCAP_PROMPT_TIMEOUT
# seconds (default: 10), the prompt is cancelled and the existing version is kept.
#
# $1 the new URCap version that would be installed
# reads URCAP_STORAGE for the prompt message
# reads URCAP_PROMPT_TIMEOUT (env, optional) for the timeout in seconds
# returns 0 if the user accepted the update, 1 otherwise (including on timeout)
prompt_urcap_update()
{
  local new_version=$1
  local timeout=${URCAP_PROMPT_TIMEOUT:-10}
  local answer=""

  echo "An older version of the External Control URCap is already present in ${URCAP_STORAGE}."
  echo "Do you want to remove it and download the latest version (${new_version})? [y/N] (auto-N in ${timeout}s)"
  if ! read -r -t "$timeout" answer; then
    answer=""
    echo # newline after the timed-out prompt
    echo "No answer within ${timeout}s, continuing with the existing version."
  fi
  case "$answer" in
    [yY][eE][sS]|[yY])
      return 0
      ;;
    *)
      return 1
      ;;
  esac
}

post_setup_polyscopex()
{

  if [[ "$URSIM_VERSION" == "10.7.0" ]]; then
    get_download_url_urcapx 0.1.0
  else
    get_download_url_urcapx latest
  fi
  mkdir -p "${URCAP_STORAGE}"
  urcapx_file="${URCAP_STORAGE}/external-control-$URCAPX_VERSION.urcapx"
  if [[ ! -f "$urcapx_file" ]]; then
    echo "Downloading External Control URCapX version ${URCAPX_VERSION}"
    curl -L -o "$urcapx_file" "$URCAPX_DOWNLOAD_URL"
  fi

  # Prefer a published host mapping for HTTP (needed on Docker Desktop / NAT where the
  # container IP is unreachable). Fall back to the container IP when nothing is published.
  local forwarded_endpoint http_host
  if [[ "$HOST_NETWORK" == true ]]; then
    forwarded_endpoint=""
    http_host="$HOST_NETWORK_ADDRESS"
  elif forwarded_endpoint=$(get_forwarded_access_endpoint 80); then
    http_host="$forwarded_endpoint"
  else
    http_host="$IP_ADDRESS"
  fi
  local base_url="http://${http_host}"
  local urcaps_url="${base_url}/universal-robots/urservice/api/v1/urcaps"

  echo -ne "Starting URSim. Waiting for UrService to be up..."
  status_code=$(curl --retry-connrefused --max-time 5 -f --write-out "%{http_code}" --silent --output /dev/null "$urcaps_url")

  until [ "$status_code" == "200" ]
  do
    sleep 1
    echo -ne "."
    status_code=$(curl --retry-connrefused --max-time 5 -f --write-out "%{http_code}" --silent --output /dev/null "$urcaps_url")
  done

  echo ""; echo "UrService is up"

  echo "Installing URCapX $urcapx_file"
  curl --location --request POST  --silent --output /dev/null "$urcaps_url" --form urcapxFile=@"${urcapx_file}"
  echo "";

  if [[ "$HOST_NETWORK" == true ]]; then
    echo -e "\nURSim uses the host network. To access PolyScopeX, open the following URL in a web browser."
    printf "\n\n\thttp://%s\n\n" "$HOST_NETWORK_ADDRESS"
    return 0
  fi

  echo -e "\nTo access PolyScopeX, open the following URL in a web browser."
  printf "\n\n\thttp://%s\n\n" "$IP_ADDRESS"

  echo "NOTE: The container-IP access will only work when the browser can reach Docker's bridge network. This is typically not the case when using Docker Desktop."
  if [[ -n "$forwarded_endpoint" ]]; then
    echo "The published PolyScope X endpoint is shown below. If you want to have the robot interface accessible from a remote client, override -f to bind the GUI port (80) to a reachable interface."
    printf "\n\tAccess PolyScope X: http://%s\n\n" "$forwarded_endpoint"
  else
    printf "\n"
  fi
}

# Replace a short model name with the full model name, e.g. ur17g -> ur17g-1300. Other names are
# returned unchanged.
# $1 robot model e.g. ur17g
expand_robot_model()
{
  case $1 in
    ur10g) echo "ur10g-1750" ;;
    ur17g) echo "ur17g-1300" ;;
    ur18g) echo "ur18g-950" ;;
    *) echo "$1" ;;
  esac
}

parse_arguments(){
  EXTRA_DOCKER_ENV=()
  while getopts ":hm:v:p:c:u:i:f:e:n:r:I:a:dtH" option; do
    case $option in
      h) # display Help
        help
        exit;;
      m) # robot model
        ROBOT_MODEL=$(expand_robot_model "${OPTARG}")
        ;;
      v) # ursim_version
        URSIM_VERSION=${OPTARG}
        ;;
      p) # program_folder
        PROGRAM_STORAGE_ARG=${OPTARG}
        ;;
      c) # citadel_db_folder
        CITADEL_DB_STORAGE_ARG=${OPTARG}
        ;;
      u) # urcaps_folder
        URCAP_STORAGE_ARG=${OPTARG}
        ;;
      i) # IP address
        IP_ADDRESS=${OPTARG}
        IP_GIVEN=true
        ;;
      H) # host network
        HOST_NETWORK=true
        ;;
      f) # forward ports
        PORT_FORWARDING=${OPTARG}
        ;;
      a) # additional docker run options
        DOCKER_ARGS=${OPTARG}
        ;;
      e) # extra container environment variable
        if [[ ! "$OPTARG" =~ ^[A-Za-z_][A-Za-z0-9_]*= ]]; then
          echo "Error: -e expects KEY=VALUE. Given: $OPTARG"
          exit 1
        fi
        EXTRA_DOCKER_ENV+=("$OPTARG")
        ;;
      n) # container_name
        CONTAINER_NAME=${OPTARG}
        ;;
      r) # image registry
        IMAGE_REGISTRY=${OPTARG}
        REGISTRY_GIVEN=true
        ;;
      I) # full image override
        IMAGE_OVERRIDE=${OPTARG}
        ;;
      d) # detached mode
        DETACHED=true
        ;;
      t) # test run
        TEST_RUN=true
        ;;
      \?) # invalid option
        echo "Error: Invalid option"
        help
        exit 1
        ;;
      :) # option missing its required value
        echo "Error: Option -${OPTARG} requires a value"
        help
        exit 1
        ;;
    esac
  done
  if [[ -n "$IMAGE_OVERRIDE" && "$REGISTRY_GIVEN" == true ]]; then
    echo "Note: -I takes precedence over -r; using image ${IMAGE_OVERRIDE}."
  fi
}

# Reject or drop options that do not apply when the container uses the host network.
# reads HOST_NETWORK, IP_GIVEN, PORT_FORWARDING
# clears PORT_FORWARDING in host network mode
check_host_network_options()
{
  [[ "$HOST_NETWORK" == true ]] || return 0
  if [[ "$IP_GIVEN" == true ]]; then
    echo "Error: -i cannot be combined with -H. With the host network the robot is reachable at ${HOST_NETWORK_ADDRESS}."
    exit 1
  fi
  if [[ -n "$PORT_FORWARDING" && "$PORT_FORWARDING" != "DISABLED" ]]; then
    echo "Warning: -f is ignored with -H. All container ports are directly available on the host."
  fi
  PORT_FORWARDING=""
}

# Image passed to docker run. An explicit -I override wins. A -r selection is
# kept as requested, so a registry that only publishes that tag can still start.
# Otherwise the registry, series and version form <registry>/ursim_<series>:<version>.
get_image_name()
{
  if [ -n "$IMAGE_OVERRIDE" ]; then
    echo "$IMAGE_OVERRIDE"
  elif [ -n "$SELECTED_IMAGE" ]; then
    echo "$SELECTED_IMAGE"
  else
    echo "${IMAGE_REGISTRY%/}/ursim_${ROBOT_SERIES}:${URSIM_VERSION}"
  fi
}

# As users can specify the model and / or URSim version, we can infer the rest of the parameters
# based on that. If no model is specified it should default to a ur5 / ur5e.
fill_information() {
  # If no robot model is given, set a ur5 based on the series
  if [ -z "$ROBOT_MODEL" ]; then 
    echo "No robot model given. Inferring from series"
    if [ -z "$ROBOT_SERIES" ]; then
      get_series_from_version
    fi
    if [[ "$ROBOT_SERIES" == "cb3" ]]; then
      ROBOT_MODEL=ur5
    else
      ROBOT_MODEL=ur5e
    fi
  elif [ "$URSIM_VERSION" == "latest" ]; then
    get_series_from_model "$ROBOT_MODEL"
  else
    get_series_from_version
  fi
}

get_version_from_latest()
{
  local IMAGE_URSIM_VERSION
  # Inspect the image's URSim version if the image is locally available. This is especially
  # important when we use the "latest" tag, as we don't know the version hiding behind this and it
  # could be potentially older.
  IMAGE_URSIM_VERSION=$(docker image inspect "$(get_image_name)" 2>/dev/null | grep -Po '"build_version": "URSim Version: \K[^"]*') || true
  if [ -n "$IMAGE_URSIM_VERSION" ]; then
    URSIM_VERSION="$IMAGE_URSIM_VERSION"
  fi
}

# Add container environment variables that a robot model needs. A value given with -e takes
# precedence over a model default.
# expects the unstripped model in ROBOT_MODEL, e.g. ur17g-1300
setup_model_specific_env()
{
  local -a model_env=()
  case $ROBOT_MODEL in
    ur10g-1750|ur17g-1300|ur18g-950)
      # G-series arms have a CB7 control box and Tool Flange V2. Without these variables the URSim
      # image enumerates CB5 and Tool Flange V1.
      model_env=("CB_TYPE=CB7" "TF_TYPE_CONTROLLER=TF_V2")
      ;;
  esac

  local default_pair key existing_pair given
  for default_pair in "${model_env[@]}"; do
    key="${default_pair%%=*}"
    given=false
    for existing_pair in "${EXTRA_DOCKER_ENV[@]}"; do
      if [[ "${existing_pair%%=*}" == "$key" ]]; then
        given=true
        break
      fi
    done
    if [[ "$given" == false ]]; then
      EXTRA_DOCKER_ENV+=("$default_pair")
    fi
  done
}

test_input_handling() {
  parse_arguments "$@"
  fill_information

  echo "Running in test mode"
  echo "ROBOT_MODEL: $ROBOT_MODEL"
  echo "ROBOT_SERIES: $ROBOT_SERIES"
  echo "URSIM_VERSION: $URSIM_VERSION"

  TEST_RUN=true
  validate_parameters
}

main() {
  parse_arguments "$@"
  check_host_network_options

  fill_information
  # An arbitrary -I image has no URSim build_version label we can read this way.
  # For -r, remember the requested tag first. Inspection may replace URSIM_VERSION
  # with the cached image's build version for checks and setup, without changing
  # the image that docker run uses.
  if [ -z "$IMAGE_OVERRIDE" ]; then
    if [ "$REGISTRY_GIVEN" = true ]; then
      SELECTED_IMAGE="${IMAGE_REGISTRY%/}/ursim_${ROBOT_SERIES}:${URSIM_VERSION}"
    fi
    get_version_from_latest
  fi

  echo "ROBOT_MODEL: $ROBOT_MODEL"
  echo "ROBOT_SERIES: $ROBOT_SERIES"
  echo "URSIM_VERSION: $URSIM_VERSION"

  validate_parameters
  setup_model_specific_env

  URCAP_STORAGE="${PERSISTENT_BASE}/${ROBOT_SERIES}/urcaps"
  PROGRAM_STORAGE="${PERSISTENT_BASE}/${ROBOT_SERIES}/${ROBOT_MODEL}/programs"
  POLYSCOPE_STORAGE="${PERSISTENT_BASE}/${ROBOT_SERIES}/${ROBOT_MODEL}/polyscope"

  strip_robot_model "$ROBOT_MODEL" "$ROBOT_SERIES"

  if [ -z "$PORT_FORWARDING" ] && [ "$HOST_NETWORK" != true ]; then
    if [ "$ROBOT_SERIES" == "polyscopex" ]; then
      PORT_FORWARDING=$PORT_FORWARDING_WITHOUT_DASHBOARD
    else
      PORT_FORWARDING=$PORT_FORWARDING_WITH_DASHBOARD
    fi
  fi

  if [ "$PORT_FORWARDING" == "DISABLED" ]; then
    echo "Port forwarding disabled"
    PORT_FORWARDING=""
  fi

  if [ -n "$PROGRAM_STORAGE_ARG" ]; then
    PROGRAM_STORAGE="$PROGRAM_STORAGE_ARG"
  fi
  if [ -n "$URCAP_STORAGE_ARG" ]; then
    URCAP_STORAGE="$URCAP_STORAGE_ARG"
  fi

  local -a net_args
  if [ "$HOST_NETWORK" = true ]; then
    net_args=(--net host)
  else
    # Check whether network already exists
    if ! docker network inspect ursim_net &> /dev/null; then
    #if [ $? -ne 0 ]; then
      echo "Creating ursim_net"
      docker network create --subnet=192.168.56.0/24 ursim_net
    fi
    net_args=(--net ursim_net --ip "$IP_ADDRESS")
  fi
  if [ "$ROBOT_SERIES" == "polyscopex" ]; then
    mkdir -p "${PROGRAM_STORAGE}"
    PROGRAM_STORAGE=$(realpath "$PROGRAM_STORAGE")

    docker_args=(docker run --rm -d
        "${net_args[@]}"
        --privileged
        -v /var/lib/docker
        -v "${PROGRAM_STORAGE}:/ur/bin/backend/applications"
        -e "ROBOT_TYPE=${ROBOT_MODEL}"
    )

    if [ -n "$CITADEL_DB_STORAGE_ARG" ]; then
      mkdir -p "$CITADEL_DB_STORAGE_ARG"
      CITADEL_DB_STORAGE=$(realpath "$CITADEL_DB_STORAGE_ARG")
      docker_args+=(-v "${CITADEL_DB_STORAGE}:/citadelDB")
    fi

    verlte "10.7.0" "$URSIM_VERSION" && verlte "$URSIM_VERSION" "10.8.0" && \
      docker_args+=(-e "ROBOT_TYPE_CONTROLLER=${ROBOT_MODEL}")

  else
    # Create local storage for programs and URCaps
    mkdir -p "${URCAP_STORAGE}"
    mkdir -p "${PROGRAM_STORAGE}"
    URCAP_STORAGE=$(realpath "$URCAP_STORAGE")
    PROGRAM_STORAGE=$(realpath "$PROGRAM_STORAGE")

    # Download external_control URCap
    get_download_url_urcap $URCAP_VERSION
    download_urcap=false
    if [[ ! -f "${URCAP_STORAGE}/externalcontrol-${URCAP_VERSION}.jar" ]]; then
      # if externalcontrol-<version>.jar does exist with another version, prompt the user whether
      # the newer version should be downloaded and used.
      shopt -s nullglob
      existing_urcaps=( "${URCAP_STORAGE}"/externalcontrol-*.jar )
      if ((${#existing_urcaps[@]})); then
        if prompt_urcap_update "$URCAP_VERSION"; then
          rm -f "${URCAP_STORAGE}/externalcontrol-"*.jar
          download_urcap=true
        else
          echo "Continuing without downloading the latest version. The older version will be used."
        fi
      else
        download_urcap=true
      fi
      if [[ $download_urcap = true ]]; then
        echo "Downloading and installing External Control URCap version ${URCAP_VERSION}"
        if curl -L -o "${URCAP_STORAGE}/externalcontrol-${URCAP_VERSION}.jar" "$URCAP_DOWNLOAD_URL"; then
          if ((${#existing_urcaps[@]})); then
            rm -f "${existing_urcaps[@]}"
          fi
        fi
      fi
    fi

    docker_args=(docker run --rm -d
        "${net_args[@]}"
        -v "${URCAP_STORAGE}:/urcaps"
        -v "${PROGRAM_STORAGE}:/ursim/programs"
        -v "${POLYSCOPE_STORAGE}:/ursim/.polyscope"
        -e "ROBOT_MODEL=${ROBOT_MODEL}"
    )
  fi

  if [[ -n "$PORT_FORWARDING" ]]; then
    local -a port_forwarding_args
    read -r -a port_forwarding_args <<< "$PORT_FORWARDING"
    docker_args+=("${port_forwarding_args[@]}")
  fi
  local env_pair
  for env_pair in "${EXTRA_DOCKER_ENV[@]}"; do
    docker_args+=(-e "$env_pair")
  done
  if [[ -n "$DOCKER_ARGS" ]]; then
    local -a extra_docker_args
    read -r -a extra_docker_args <<< "${DOCKER_ARGS//$'\n'/ }"
    docker_args+=("${extra_docker_args[@]}")
  fi
  docker_args+=(--name "$CONTAINER_NAME" "$(get_image_name)")

  if [ "$TEST_RUN" = true ]; then
    echo "${docker_args[*]}" | tr -s ' '
    exit 0
  fi
  "${docker_args[@]}" || exit 2

  # Stop container when interrupted
  TRAP_CMD="
  echo \"killing ursim\";
  docker container kill $CONTAINER_NAME >> /dev/null;
  docker container wait $CONTAINER_NAME >> /dev/null;
  echo \"done\";
  exit
  "
  trap "$TRAP_CMD" SIGINT SIGTERM


  eval "post_setup_${ROBOT_SERIES}"

  if [ "$DETACHED" = false ]; then
  echo "To exit, press CTRL+C"
    while :
    do
      sleep 1
    done
  else
    echo "To kill it, please execute 'docker stop $CONTAINER_NAME'"
  fi
}

if [[ "${BASH_SOURCE[0]}" == "${0}" ]]
then
  main "$@"
fi
