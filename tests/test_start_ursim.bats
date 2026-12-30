setup_file() {
  echo "Pulling latest URSim Docker images for CB3 and PolyScope 5"
  docker pull universalrobots/ursim_cb3:latest
  docker pull universalrobots/ursim_e-series:latest
}

setup() {
    # get the containing directory of this file
    # use $BATS_TEST_FILENAME instead of ${BASH_SOURCE[0]} or $0,
    # as those will point to the bats executable's location or the preprocessed file respectively
    DIR="$( cd "$( dirname "$BATS_TEST_FILENAME" )" >/dev/null 2>&1 && pwd )"
    # make executables in src/ visible to PATH
    source $DIR/../scripts/start_ursim.sh
}

@test "test_get_version_from_release_url" {
  effective_url="https://github.com/UniversalRobots/Universal_Robots_ExternalControl_URCapX/releases/0.1.0"

  VERSION=$(get_version_from_release_url "$effective_url")

  [ "$VERSION" = "0.1.0" ]
}

@test "test_get_download_url_urcapx" {
  get_download_url_urcapx "0.1.0"
  echo "Download URL: $URCAPX_DOWNLOAD_URL"
  echo "URCAPX_VERSION: $URCAPX_VERSION"
  [ "$URCAPX_DOWNLOAD_URL" = "https://github.com/UniversalRobots/Universal_Robots_ExternalControl_URCapX/releases/download/0.1.0/external-control-0.1.0.urcapx" ]
}

@test "test_get_download_url_urcap" {
  get_download_url_urcap "1.0.5"
  echo "Download URL: $URCAP_DOWNLOAD_URL"
  echo "URCAP_VERSION: $URCAP_VERSION"
  [ "$URCAP_DOWNLOAD_URL" = "https://github.com/UniversalRobots/Universal_Robots_ExternalControl_URCap/releases/download/v1.0.5/externalcontrol-1.0.5.jar" ]
}

@test "test get_series_from_model" {
  get_series_from_model "ur10e"
  echo "ROBOT_SERIES: $ROBOT_SERIES"
  [ "$ROBOT_SERIES" = "e-series" ]

  get_series_from_model "ur3"
  echo "ROBOT_SERIES: $ROBOT_SERIES"
  [ "$ROBOT_SERIES" = "cb3" ]

  get_series_from_model "ur15"
  echo "ROBOT_SERIES: $ROBOT_SERIES"
  [ "$ROBOT_SERIES" = "e-series" ]

  get_series_from_model "ur20"
  echo "ROBOT_SERIES: $ROBOT_SERIES"
  [ "$ROBOT_SERIES" = "e-series" ]

  get_series_from_model "ur30"
  echo "ROBOT_SERIES: $ROBOT_SERIES"
  [ "$ROBOT_SERIES" = "e-series" ]

  get_series_from_model "ur10g-1750"
  echo "ROBOT_SERIES: $ROBOT_SERIES"
  [ "$ROBOT_SERIES" = "polyscopex" ]

  get_series_from_model "ur17g-1300"
  echo "ROBOT_SERIES: $ROBOT_SERIES"
  [ "$ROBOT_SERIES" = "polyscopex" ]

  get_series_from_model "ur18g-950"
  echo "ROBOT_SERIES: $ROBOT_SERIES"
  [ "$ROBOT_SERIES" = "polyscopex" ]

  for model in ur10g ur17g ur18g; do
    run get_series_from_model "$model"
    [ $status -eq 1 ]
  done

  run get_series_from_model "notarobotname"
  [ $status -eq 1 ]
}

@test "latest cb3" {
  test_input_handling -m ur3
  [ "$ROBOT_MODEL" = "ur3" ]
  [ "$ROBOT_SERIES" = "cb3" ]
  [ "$URSIM_VERSION" = "latest" ]
}

@test "specific cb3" {
  test_input_handling -m ur10 -v 3.14.3
  [ "$ROBOT_MODEL" = "ur10" ]
  [ "$ROBOT_SERIES" = "cb3" ]
  [ "$URSIM_VERSION" = "3.14.3" ]
}

@test "cb3_version too low fails" {
  run test_input_handling -m ur10 -v 3.10.1
  echo "$output"
  [ $status -eq 1 ]
}

@test "cb3 version with e-series-model fails" {
  run test_input_handling -m ur10e -v 3.12.1
  echo "$output"
  [ $status -eq 1 ]

  run test_input_handling -m ur20 -v 3.12.1
  echo "$output"
  [ $status -eq 1 ]
}

@test "cb3 series from version string" {
  test_input_handling -v 3.14.3
  [ "$ROBOT_SERIES" = "cb3" ]
}

@test "latest e-series" {
  test_input_handling -m ur5e
  [ "$ROBOT_MODEL" = "ur5e" ]
  [ "$ROBOT_SERIES" = "e-series" ]
  [ "$URSIM_VERSION" = "latest" ]
}

@test "specific e-series" {
  test_input_handling -m ur10e -v 5.18.0
  [ "$ROBOT_MODEL" = "ur10e" ]
  [ "$ROBOT_SERIES" = "e-series" ]
  [ "$URSIM_VERSION" = "5.18.0" ]
}

@test "e-series too low fails" {
  run test_input_handling -m ur10e -v 5.1.0
  echo "$output"
  [ $status -eq 1 ]
}

@test "e-series version with cb3 model fails" {
  run test_input_handling -m ur10 -v 5.21.0
  echo "$output"
  [ $status -eq 1 ]
}

@test "e-series series from version string" {
  test_input_handling -v 5.18.0
  [ "$ROBOT_SERIES" = "e-series" ]
}


@test "specific polyscopex" {
  test_input_handling -m ur10e -v 10.7.0
  [ "$ROBOT_MODEL" = "ur10e" ]
  [ "$ROBOT_SERIES" = "polyscopex" ]
  [ "$URSIM_VERSION" = "10.7.0" ]
}

@test "polyscopex too low fails" {
  run test_input_handling -m ur10e -v 10.1.0
  echo "$output"
  [ $status -eq 1 ]
}

@test "polyscopex version with cb3 model fails" {
  run test_input_handling -m ur10 -v 10.7.0
  echo "$output"
  [ $status -eq 1 ]
}

@test "polyscopex series from version string" {
  test_input_handling -v 10.7.0
  [ "$ROBOT_SERIES" = "polyscopex" ]
}

@test "polyscopex preview tag is accepted" {
  test_input_handling -m ur7e -v 10.15.0-preview-1
  [ "$ROBOT_MODEL" = "ur7e" ]
  [ "$ROBOT_SERIES" = "polyscopex" ]
  [ "$URSIM_VERSION" = "10.15.0-preview-1" ]
}

@test "extra container environment is forwarded" {
  run main -m ur7e -v 10.15.0 -e CB_TYPE=CB7 -e TF_TYPE_CONTROLLER=TF_V2 -t
  echo "$output"
  [ $status -eq 0 ]
  [[ "$output" == *"-e CB_TYPE=CB7"* ]]
  [[ "$output" == *"-e TF_TYPE_CONTROLLER=TF_V2"* ]]
  [[ "$output" == *"universalrobots/ursim_polyscopex:10.15.0"* ]]
}

@test "g-series model sets CB7 and tool flange V2 automatically" {
  for model in ur10g-1750 ur17g-1300 ur18g-950; do
    run main -m $model -v 10.15.0 -t
    echo "$output"
    [ $status -eq 0 ]
    [[ "$output" == *"-e CB_TYPE=CB7"* ]]
    [[ "$output" == *"-e TF_TYPE_CONTROLLER=TF_V2"* ]]
  done
}

@test "g-series environment given with -e takes precedence" {
  run main -m ur17g-1300 -v 10.15.0 -e CB_TYPE=CB5 -t
  echo "$output"
  [ $status -eq 0 ]
  [[ "$output" == *"-e CB_TYPE=CB5"* ]]
  [[ "$output" != *"CB_TYPE=CB7"* ]]
  [[ "$output" == *"-e TF_TYPE_CONTROLLER=TF_V2"* ]]
}

@test "g-series short model names are expanded" {
  for pair in ur10g:ur10g-1750 ur17g:ur17g-1300 ur18g:ur18g-950; do
    for version in 10.15.0 latest; do
      run test_input_handling -m "${pair%%:*}" -v "$version"
      echo "$output"
      [ $status -eq 0 ]
      [[ "$output" == *"ROBOT_MODEL: ${pair#*:}"* ]]
      [[ "$output" == *"ROBOT_SERIES: polyscopex"* ]]
    done
  done
}

@test "g-series short model name starts the full model" {
  run main -m ur17g -v 10.15.0 -t
  echo "$output"
  [ $status -eq 0 ]
  [[ "$output" == *"-e ROBOT_TYPE=UR17g-1300"* ]]
  [[ "$output" == *"-e CB_TYPE=CB7"* ]]
  [[ "$output" == *"-e TF_TYPE_CONTROLLER=TF_V2"* ]]
}

@test "non g-series model does not set CB7 and tool flange V2" {
  run main -m ur7e -v 10.15.0 -t
  echo "$output"
  [ $status -eq 0 ]
  [[ "$output" != *"CB_TYPE"* ]]
  [[ "$output" != *"TF_TYPE_CONTROLLER"* ]]
}

@test "invalid extra container environment is rejected" {
  run main -m ur7e -v 10.15.0 -e CB7 -t
  echo "$output"
  [ $status -eq 1 ]
  [[ "$output" == *"expects KEY=VALUE"* ]]
}

@test "no arguments results in e-series ur5e" {
  test_input_handling
  [ "$ROBOT_MODEL" = "ur5e" ]
  [ "$ROBOT_SERIES" = "e-series" ]
  [ "$URSIM_VERSION" = "latest" ]
}

@test "test ur7e min version" {
  run test_input_handling -m ur7e -v 3.14.3
  echo "$output"
  [ $status -eq 1 ]
  run test_input_handling -m ur7e -v 5.21.0
  echo "$output"
  [ $status -eq 1 ]
  run test_input_handling -m ur7e -v 10.8.0
  echo "$output"
  [ $status -eq 1 ]

  run test_input_handling -m ur7e -v 5.22.0
  echo "$output"
  [ $status -eq 0 ]

  run test_input_handling -m ur7e -v 10.9.0
  echo "$output"
  [ $status -eq 0 ]
}

@test "test ur12e min version" {
  run test_input_handling -m ur12e -v 3.14.3
  echo "$output"
  [ $status -eq 1 ]
  run test_input_handling -m ur12e -v 5.21.0
  echo "$output"
  [ $status -eq 1 ]
  run test_input_handling -m ur12e -v 10.8.0
  echo "$output"
  [ $status -eq 1 ]

  run test_input_handling -m ur12e -v 5.22.0
  echo "$output"
  [ $status -eq 0 ]

  run test_input_handling -m ur12e -v 10.9.0
  echo "$output"
  [ $status -eq 0 ]
}

@test "test ur15 min version" {
  run test_input_handling -m ur15 -v 3.14.3
  echo "$output"
  [ $status -eq 1 ]
  run test_input_handling -m ur15 -v 5.21.0
  echo "$output"
  [ $status -eq 1 ]
  run test_input_handling -m ur15 -v 10.7.0
  echo "$output"
  [ $status -eq 1 ]

  run test_input_handling -m ur15 -v 5.22.0
  echo "$output"
  [ $status -eq 0 ]
  run test_input_handling -m ur15 -v 10.8.0
  echo "$output"
  [ $status -eq 0 ]
}

@test "test ur20 min version" {
  run test_input_handling -m ur20 -v 3.14.3
  echo "$output"
  [ $status -eq 1 ]
  run test_input_handling -m ur20 -v 5.13.9
  echo "$output"
  [ $status -eq 1 ]
  run test_input_handling -m ur20 -v 5.14.0
  echo "$output"
  [ $status -eq 0 ]
  run test_input_handling -m ur20 -v 10.7.0
  echo "$output"
  [ $status -eq 0 ]
}

@test "test ur30 min version" {
  run test_input_handling -m ur30 -v 3.14.3
  echo "$output"
  [ $status -eq 1 ]
  run test_input_handling -m ur30 -v 5.14.9
  echo "$output"
  [ $status -eq 1 ]
  run test_input_handling -m ur30 -v 5.15.0
  echo "$output"
  [ $status -eq 0 ]
  run test_input_handling -m ur30 -v 10.7.0
  echo "$output"
  [ $status -eq 0 ]
}

@test "test ur8long min version" {
  run test_input_handling -m ur8long -v 3.14.3
  echo "$output"
  [ $status -eq 1 ]
  run test_input_handling -m ur8long -v 5.22.3
  echo "$output"
  [ $status -eq 1 ]
  run test_input_handling -m ur8long -v 5.23.0
  echo "$output"
  [ $status -eq 0 ]
  run test_input_handling -m ur8long -v 10.10.0
  echo "$output"
  [ $status -eq 1 ]
  run test_input_handling -m ur8long -v 10.11.0
  echo "$output"
  [ $status -eq 0 ]
}

@test "test ur18 min version" {
  run test_input_handling -m ur18 -v 3.14.3
  echo "$output"
  [ $status -eq 1 ]
  run test_input_handling -m ur18 -v 5.22.3
  echo "$output"
  [ $status -eq 1 ]
  run test_input_handling -m ur18 -v 5.23.0
  echo "$output"
  [ $status -eq 0 ]
  run test_input_handling -m ur18 -v 10.10.0
  echo "$output"
  [ $status -eq 1 ]
  run test_input_handling -m ur18 -v 10.11.0
  echo "$output"
  [ $status -eq 0 ]
}

@test "test g-series min version" {
  for model in ur10g-1750 ur17g-1300 ur18g-950; do
    run test_input_handling -m "$model" -v 5.25.1
    echo "$output"
    [ $status -eq 1 ]

    run test_input_handling -m "$model" -v 10.14.9
    echo "$output"
    [ $status -eq 1 ]

    run test_input_handling -m "$model" -v 10.15.0
    echo "$output"
    [ $status -eq 0 ]

    run test_input_handling -m "$model"
    echo "$output"
    [ $status -eq 0 ]
  done
}

@test "unsupported versions raise error" {
  run main -v 1.2.3 -t
  echo "$output"
  [ $status -eq 1 ]
  run main -v 2.0.0 -t
  echo "$output"
  [ $status -eq 1 ]
  run main -v 10.1.0 -t
  echo "$output"
  [ $status -eq 1 ]
  run main -v 6.99.123 -t
  echo "$output"
  [ $status -eq 1 ]
}

@test "docker image cb3 latest" {
  run main -m ur3 -t
  echo "$output"
  image=$(echo "$output" | tail -n1 | awk '{ print $NF }')
  [ $status -eq 0 ]
  [[ "$image" =~ universalrobots/ursim_cb3:[0-9]+\.[0-9]+\.[0-9]+ ]]
}

@test "docker image e-series latest" {
  run main -m ur3e -t
  echo "$output"
  image=$(echo "$output" | tail -n1 | awk '{ print $NF }')
  [ $status -eq 0 ]
  [[ "$image" =~ universalrobots/ursim_e-series:[0-9]+\.[0-9]+\.[0-9]+ ]]
}

@test "docker image cb3 specific" {
  run main -v 3.14.3 -t
  echo "$output"
  image=$(echo "$output" | tail -n1 | awk '{ print $NF }')
  [ $status -eq 0 ]
  [ "$image" == "universalrobots/ursim_cb3:3.14.3" ]
}

@test "docker image e-series specific" {
  run main -v 5.21.0 -t
  echo "$output"
  image=$(echo "$output" | tail -n1 | awk '{ print $NF }')
  [ $status -eq 0 ]
  [ "$image" == "universalrobots/ursim_e-series:5.21.0" ]
}

@test "custom registry cb3" {
  run main -r registry.example.com/ur -v 3.14.3 -t
  echo "$output"
  image=$(echo "$output" | tail -n1 | awk '{ print $NF }')
  [ $status -eq 0 ]
  [ "$image" == "registry.example.com/ur/ursim_cb3:3.14.3" ]
}

@test "custom registry strips trailing slash" {
  run main -r registry.example.com/ur/ -v 5.21.0 -t
  echo "$output"
  image=$(echo "$output" | tail -n1 | awk '{ print $NF }')
  [ $status -eq 0 ]
  [ "$image" == "registry.example.com/ur/ursim_e-series:5.21.0" ]
}

@test "custom registry keeps requested latest tag" {
  docker tag universalrobots/ursim_e-series:latest registry.example.com/ur/ursim_e-series:latest
  run main -r registry.example.com/ur -m ur3e -t
  local cmd_status=$status
  docker rmi registry.example.com/ur/ursim_e-series:latest >/dev/null
  echo "$output"
  [ "$cmd_status" -eq 0 ]
  image=$(echo "$output" | tail -n1 | awk '{ print $NF }')
  [ "$image" == "registry.example.com/ur/ursim_e-series:latest" ]
  version=$(echo "$output" | grep -Po 'URSIM_VERSION: \K.*')
  [[ "$version" =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]]
}

@test "custom registry polyscopex" {
  run main -r myreg -v 10.13.0 -t
  echo "$output"
  image=$(echo "$output" | tail -n1 | awk '{ print $NF }')
  [ $status -eq 0 ]
  [ "$image" == "myreg/ursim_polyscopex:10.13.0" ]
}

@test "image override keeps polyscopex arguments" {
  run main -I registry.example.com/robots/custom-ursim:latest -m ur10g-1750 -v 10.15.0 -t
  echo "$output"
  [ $status -eq 0 ]
  image=$(echo "$output" | tail -n1 | awk '{ print $NF }')
  [ "$image" == "registry.example.com/robots/custom-ursim:latest" ]
  [[ "$output" == *"--privileged"* ]]
  [[ "$output" == *"ROBOT_TYPE=UR10g-1750"* ]]
}

@test "image override takes precedence over registry" {
  run main -I a/b:c -r x -t
  echo "$output"
  [ $status -eq 0 ]
  image=$(echo "$output" | tail -n1 | awk '{ print $NF }')
  [ "$image" == "a/b:c" ]
  [[ "$output" == *"takes precedence"* ]]
}

@test "registry and image options require a value" {
  run main -t -r
  echo "$output"
  [ $status -eq 1 ]
  [[ "$output" == *"Option -r requires a value"* ]]

  run main -t -I
  echo "$output"
  [ $status -eq 1 ]
  [[ "$output" == *"Option -I requires a value"* ]]
}

@test "image override allows ur8long and ur18 without an explicit version" {
  for robot_model in ur8long ur18; do
    run main -I registry.example.com/robots/custom-ursim:latest -m "$robot_model" -t
    echo "$output"
    [ $status -eq 0 ]
    image=$(echo "$output" | tail -n1 | awk '{ print $NF }')
    [ "$image" == "registry.example.com/robots/custom-ursim:latest" ]
  done
}

@test "strip robot model cb3" {
  run main -m ur3 -t
  echo "$output"
  [ $status -eq 0 ]
  model=$(echo "$output" | tail -n1 | grep -Po '-e ROBOT_MODEL=\w+' | cut -d '=' -f2)
  [ "$model" == "UR3" ]

  run main -m ur10 -t
  echo "$output"
  [ $status -eq 0 ]
  model=$(echo "$output" | tail -n1 | grep -Po '-e ROBOT_MODEL=\w+' | cut -d '=' -f2)
  [ "$model" == "UR10" ]
}

@test "strip robot model e-series" {
  run main -m ur3e -v 5.21.0 -t
  echo "$output"
  [ $status -eq 0 ]
  model=$(echo "$output" | tail -n1 | grep -Po '-e ROBOT_MODEL=\w+' | cut -d '=' -f2)
  [ "$model" == "UR3" ]

  run main -m ur10e -v 5.21.0 -t
  echo "$output"
  [ $status -eq 0 ]
  model=$(echo "$output" | tail -n1 | grep -Po '-e ROBOT_MODEL=\w+' | cut -d '=' -f2)
  [ "$model" == "UR10" ]

  run main -m ur30 -v 5.21.0 -t
  echo "$output"
  [ $status -eq 0 ]
  model=$(echo "$output" | tail -n1 | grep -Po '-e ROBOT_MODEL=\w+' | cut -d '=' -f2)
  [ "$model" == "UR30" ]
}

@test "strip robot model polyscopex" {
  run main -m ur3e -v 10.7.0 -t
  echo "$output"
  [ $status -eq 0 ]
  model=$(echo "$output" | tail -n1 | grep -Po '-e ROBOT_TYPE=\w+' | cut -d '=' -f2)
  [ "$model" == "UR3" ]

  run main -m ur10e -v 10.7.0 -t
  echo "$output"
  [ $status -eq 0 ]
  model=$(echo "$output" | tail -n1 | grep -Po '-e ROBOT_TYPE=\w+' | cut -d '=' -f2)
  [ "$model" == "UR10" ]

  run main -m ur30 -v 10.7.0 -t
  echo "$output"
  [ $status -eq 0 ]
  model=$(echo "$output" | tail -n1 | grep -Po '-e ROBOT_TYPE=\w+' | cut -d '=' -f2)
  [ "$model" == "UR30" ]

  for robot_model in ur10g-1750 ur17g-1300 ur18g-950; do
    run main -m "$robot_model" -v 10.15.0 -t
    echo "$output"
    [ $status -eq 0 ]
    model=$(echo "$output" | tail -n1 | grep -Po -- '-e ROBOT_TYPE=\S+' | cut -d '=' -f2)
    [ "$model" == "UR${robot_model#ur}" ]
  done
}

@test "strip_robot_model" {
  strip_robot_model ur3 cb3
  echo "Robot model is: $ROBOT_MODEL"
  [ "$ROBOT_MODEL" = "UR3" ]

  strip_robot_model ur3e e-series
  echo "Robot model is: $ROBOT_MODEL"
  [ "$ROBOT_MODEL" = "UR3" ]

  strip_robot_model ur3e polyscopex
  echo "Robot model is: $ROBOT_MODEL"
  [ "$ROBOT_MODEL" = "UR3" ]

  strip_robot_model ur20 e-series
  echo "Robot model is: $ROBOT_MODEL"
  [ "$ROBOT_MODEL" = "UR20" ]

  strip_robot_model ur30 e-series
  echo "Robot model is: $ROBOT_MODEL"
  [ "$ROBOT_MODEL" = "UR30" ]

  strip_robot_model ur20 polyscopex
  echo "Robot model is: $ROBOT_MODEL"
  [ "$ROBOT_MODEL" = "UR20" ]

  strip_robot_model ur30 polyscopex
  echo "Robot model is: $ROBOT_MODEL"
  [ "$ROBOT_MODEL" = "UR30" ]

  strip_robot_model ur7e e-series
  echo "Robot model is: $ROBOT_MODEL"
  [ "$ROBOT_MODEL" = "UR7" ]

  strip_robot_model ur7e polyscopex
  echo "Robot model is: $ROBOT_MODEL"
  [ "$ROBOT_MODEL" = "UR7e" ]

  strip_robot_model ur12e e-series
  echo "Robot model is: $ROBOT_MODEL"
  [ "$ROBOT_MODEL" = "UR12" ]

  strip_robot_model ur12e polyscopex
  echo "Robot model is: $ROBOT_MODEL"
  [ "$ROBOT_MODEL" = "UR12e" ]
}

@test "help_prints_fine" {
  run main -h
  [ $status -eq 0 ]
}

@test "setting_urcap_storage" {
  run main -t
  echo "$output"
  [ $status -eq 0 ]
  urcap_mount=$(echo "$output" | tail -n1 | grep -Po "\-v\ [\/\w+\.\-]+:\/urcaps" | cut -d ':' -f1 | cut -d " " -f 2)
  [ "$urcap_mount" = "$HOME/.ursim/e-series/urcaps" ]

  run main -t -v 3.14.3
  echo "$output"
  [ $status -eq 0 ]
  urcap_mount=$(echo "$output" | tail -n1 | grep -Po "\-v\ [\/\w+\.\-]+:\/urcaps" | cut -d ':' -f1 | cut -d " " -f 2)
  [ "$urcap_mount" = "$HOME/.ursim/cb3/urcaps" ]

  target_dir=$(mktemp -d)
  run main -u "$target_dir" -t
  echo "$output"
  [ $status -eq 0 ]
  urcap_mount=$(echo "$output" | tail -n1 | grep -Po "\-v\ [\/\w+\.\-]+:\/urcaps" | cut -d ':' -f1 | cut -d " " -f 2)
  [ "$urcap_mount" = "$target_dir" ]

}

@test "setting_program_storage" {
  run main -t
  echo "$output"
  [ $status -eq 0 ]
  program_mount=$(echo "$output" | tail -n1 | grep -Po "\-v\ [\/\w+\.\-]+:\/ursim\/programs" | cut -d ':' -f1 | cut -d " " -f 2)
  [ "$program_mount" = "$HOME/.ursim/e-series/ur5e/programs" ]

  run main -t -v 3.14.3
  echo "$output"
  [ $status -eq 0 ]
  program_mount=$(echo "$output" | tail -n1 | grep -Po "\-v\ [\/\w+\.\-]+:\/ursim\/programs" | cut -d ':' -f1 | cut -d " " -f 2)
  [ "$program_mount" = "$HOME/.ursim/cb3/ur5/programs" ]

  run main -t -v 10.7.0
  echo "$output"
  [ $status -eq 0 ]
  program_mount=$(echo "$output" | tail -n1 | grep -Po "\-v\ [\/\w+\.\-]+:\/ur\/bin\/backend\/applications" | cut -d ':' -f1 | cut -d " " -f 2)
  [ "$program_mount" = "$HOME/.ursim/polyscopex/ur5e/programs" ]

  target_dir=$(mktemp -d)
  run main -p "$target_dir" -t
  echo "$output"
  [ $status -eq 0 ]
  program_mount=$(echo "$output" | tail -n1 | grep -Po "\-v\ [\/\w+\.\-]+:\/ursim\/programs" | cut -d ':' -f1 | cut -d " " -f 2)
  [ "$program_mount" = "$target_dir" ]
}

@test "citadel_db_mounted_when_specified_for_polyscopex" {
  target_dir=$(mktemp -d)
  run main -v 10.13.0 -c "$target_dir" -t
  echo "$output"
  [ $status -eq 0 ]
  citadel_mount=$(echo "$output" | tail -n1 | grep -Po "\-v\ [\/\w+\.\-]+:\/citadelDB" | cut -d ':' -f1 | cut -d " " -f 2)
  [ "$citadel_mount" = "$target_dir" ]
}

@test "citadel_db_not_mounted_without_flag_for_polyscopex" {
  run main -v 10.13.0 -t
  echo "$output"
  [ $status -eq 0 ]
  [[ "$(echo "$output" | tail -n1)" != *"/citadelDB"* ]]
}

@test "citadel_db_not_mounted_for_e_series" {
  target_dir=$(mktemp -d)
  run main -v 5.26.0 -c "$target_dir" -t
  echo "$output"
  [ $status -eq 0 ]
  [[ "$(echo "$output" | tail -n1)" != *"/citadelDB"* ]]
}

@test "setting_ip_addresss" {
  run main -t -i 123.123.123.123
  echo "$output"
  [ $status -eq 0 ]
  ip_address=$(echo "$output" | tail -n1 | grep -o -E "\-\-ip ([0-9]+\.?)+" | cut -d " " -f2)
  [ "$ip_address" = "123.123.123.123" ]
}

# Extract -p mappings from the docker command line printed by `main -t`.
# Supports IPv4 binds, bracketed IPv6 binds, ranges, and an optional /tcp|/udp suffix.
extract_port_forwarding() {
  echo "$1" | tail -n -1 | grep -Eo "(-p[[:space:]]*(\[[^]]+\]:|[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+:)?[0-9]+(-[0-9]+)?:[0-9]+(-[0-9]+)?(/[a-z]+)?[[:space:]]*)+" | awk '{$1=$1};1'
}

port_forwarding_regex='-p[[:space:]]*(\[[^]]+\]:|[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+:)?[0-9]+(-[0-9]+)?:[0-9]+(-[0-9]+)?(/[a-z]+)?'

@test "default_port_forwarding_cb3" {
  run main -t -v 3.14.3
  echo "$output"
  [ $status -eq 0 ]
  port_forwarding=$(extract_port_forwarding "$output")
  [ "$port_forwarding" = "$PORT_FORWARDING_WITH_DASHBOARD" ]
}

@test "default_port_forwarding_e-series" {
  run main -t -v 5.21.0
  echo "$output"
  [ $status -eq 0 ]
  port_forwarding=$(extract_port_forwarding "$output")
  [ "$port_forwarding" = "$PORT_FORWARDING_WITH_DASHBOARD" ]
}

@test "default_port_forwarding_polyscopex" {
  run main -t -v 10.7.0
  echo "$output"
  [ $status -eq 0 ]
  port_forwarding=$(extract_port_forwarding "$output")
  [ "$port_forwarding" = "$PORT_FORWARDING_WITHOUT_DASHBOARD" ]
}

@test "setting_port_forwarding" {
  run main -t -f "-p 1234:1234 -p 50001-50004:60001-60004"
  echo "$output"
  [ $status -eq 0 ]
  port_forwarding=$(extract_port_forwarding "$output")
  [ "$port_forwarding" = "-p 1234:1234 -p 50001-50004:60001-60004" ]
}

@test "setting_port_forwarding with ipv6 bind address" {
  run main -t -f "-p 30001-30004:30001-30004 -p [::1]:6080:6080 -p [::1]:5900:5900"
  echo "$output"
  [ $status -eq 0 ]
  port_forwarding=$(extract_port_forwarding "$output")
  [ "$port_forwarding" = "-p 30001-30004:30001-30004 -p [::1]:6080:6080 -p [::1]:5900:5900" ]
}

@test "setting_port_forwarding with ipv6 survives pathname expansion" {
  # A file named "1" would match the character-class glob [::1] if pathname
  # expansion were left enabled while splitting PORT_FORWARDING.
  local tmpdir
  tmpdir=$(mktemp -d)
  touch "$tmpdir/1"
  pushd "$tmpdir" >/dev/null
  run main -t -f "-p [::1]:6080:6080"
  popd >/dev/null
  rm -rf "$tmpdir"
  echo "$output"
  [ $status -eq 0 ]
  port_forwarding=$(extract_port_forwarding "$output")
  [ "$port_forwarding" = "-p [::1]:6080:6080" ]
}

@test "setting_port_forwarding with ipv6 bind address and tcp suffix" {
  run main -t -f "-p [2001:db8::1]:8080:80/tcp -p [::1]:16080:6080/tcp"
  echo "$output"
  [ $status -eq 0 ]
  port_forwarding=$(extract_port_forwarding "$output")
  [ "$port_forwarding" = "-p [2001:db8::1]:8080:80/tcp -p [::1]:16080:6080/tcp" ]
}

@test "setting_port_forwarding with ipv6 range mapping" {
  run main -t -f "-p [fe80::1]:40001-40004:30001-30004"
  echo "$output"
  [ $status -eq 0 ]
  port_forwarding=$(extract_port_forwarding "$output")
  [ "$port_forwarding" = "-p [fe80::1]:40001-40004:30001-30004" ]
}

@test "extra docker arguments e-series" {
  run main -t -v 5.21.0 -a "-v /tmp/data:/data -e FOO=bar"
  echo "$output"
  [ $status -eq 0 ]
  docker_line=$(echo "$output" | tail -n1)
  [[ "$docker_line" == *"-v /tmp/data:/data"* ]]
  [[ "$docker_line" == *"-e FOO=bar"* ]]
  [[ "$docker_line" == *"universalrobots/ursim_e-series:5.21.0" ]]
}

@test "extra docker arguments polyscopex" {
  run main -t -v 10.7.0 -a "-v /tmp/data:/data -e FOO=bar"
  echo "$output"
  [ $status -eq 0 ]
  docker_line=$(echo "$output" | tail -n1)
  [[ "$docker_line" == *"-v /tmp/data:/data"* ]]
  [[ "$docker_line" == *"-e FOO=bar"* ]]
  [[ "$docker_line" == *"--privileged"* ]]
  [[ "$docker_line" == *"universalrobots/ursim_polyscopex:10.7.0" ]]
}

@test "no extra docker arguments by default" {
  run main -t -v 5.21.0
  echo "$output"
  [ $status -eq 0 ]
  docker_line=$(echo "$output" | tail -n1)
  [[ "$docker_line" != *"/tmp/data:/data"* ]]
  [[ "$docker_line" != *"FOO=bar"* ]]
}

@test "disable_port_forwarding" {
  run main -t -f "DISABLED"
  echo "$output"
  [ $status -eq 0 ]
  docker_line=$(echo "$output" | tail -n -1)
  grep -v -E -- "$port_forwarding_regex" <<< "$docker_line"
}

# Stub `docker port` for unit tests. Usage in tests:
#   DOCKER_PORT_MAP=$'6080=127.0.0.1:6080\n5900=127.0.0.1:5900'
# Each line is CONTAINER_PORT=HOST:PORT, where HOST:PORT is the output of
# `docker port CONTAINER CONTAINER_PORT/tcp`
stub_docker_port() {
  docker() {
    if [[ "$1" != "port" ]]; then
      return 1
    fi
    local requested="${3%%/*}"
    if [[ "$3" == */* && "${3##*/}" != "tcp" ]]; then
      return 1
    fi
    local line
    while IFS= read -r line; do
      [[ -z "$line" ]] && continue
      if [[ "${line%%=*}" == "$requested" ]]; then
        printf '%s\n' "${line#*=}"
        return 0
      fi
    done <<< "$DOCKER_PORT_MAP"
    return 1
  }
}

@test "get_forwarded_access_endpoint from docker port ipv4" {
  CONTAINER_NAME="ursim"
  DOCKER_PORT_MAP=$'6080=127.0.0.1:6080\n5900=127.0.0.1:5900\n80=0.0.0.0:8000'
  stub_docker_port

  run get_forwarded_access_endpoint 6080
  [ "$status" -eq 0 ]
  [ "$output" = "127.0.0.1:6080" ]

  run get_forwarded_access_endpoint 5900
  [ "$status" -eq 0 ]
  [ "$output" = "127.0.0.1:5900" ]

  run get_forwarded_access_endpoint 80
  [ "$status" -eq 0 ]
  [ "$output" = "localhost:8000" ]
}

@test "get_forwarded_access_endpoint from docker port custom and bind addresses" {
  CONTAINER_NAME="ursim"
  DOCKER_PORT_MAP=$'6080=0.0.0.0:16080\n5900=192.168.1.20:15900\n80=10.0.0.5:8080'
  stub_docker_port

  run get_forwarded_access_endpoint 6080
  [ "$status" -eq 0 ]
  [ "$output" = "localhost:16080" ]

  run get_forwarded_access_endpoint 5900
  [ "$status" -eq 0 ]
  [ "$output" = "192.168.1.20:15900" ]

  run get_forwarded_access_endpoint 80
  [ "$status" -eq 0 ]
  [ "$output" = "10.0.0.5:8080" ]
}

@test "get_forwarded_access_endpoint from docker port ipv6" {
  CONTAINER_NAME="ursim"
  DOCKER_PORT_MAP=$'80=[::1]:8080\n6080=[::]:16080\n5900=[2001:db8::1]:15900'
  stub_docker_port

  run get_forwarded_access_endpoint 80
  [ "$status" -eq 0 ]
  [ "$output" = "[::1]:8080" ]

  run get_forwarded_access_endpoint 6080
  [ "$status" -eq 0 ]
  [ "$output" = "localhost:16080" ]

  run get_forwarded_access_endpoint 5900
  [ "$status" -eq 0 ]
  [ "$output" = "[2001:db8::1]:15900" ]
}

@test "get_forwarded_access_endpoint prefers ipv4 when dual-stack" {
  CONTAINER_NAME="ursim"
  docker() {
    if [[ "$1" == "port" && "$3" == "6080/tcp" ]]; then
      printf '%s\n' '0.0.0.0:16080' '[::]:16080'
      return 0
    fi
    return 1
  }

  run get_forwarded_access_endpoint 6080
  [ "$status" -eq 0 ]
  [ "$output" = "localhost:16080" ]
}

@test "get_forwarded_access_endpoint missing mapping fails" {
  CONTAINER_NAME="ursim"
  DOCKER_PORT_MAP=$'30001=0.0.0.0:30001'
  stub_docker_port

  run get_forwarded_access_endpoint 6080
  [ "$status" -eq 1 ]

  DOCKER_PORT_MAP=""
  run get_forwarded_access_endpoint 80
  [ "$status" -eq 1 ]
}

@test "get_forwarded_access_endpoint queries tcp only" {
  CONTAINER_NAME="ursim"
  docker() {
    if [[ "$1" == "port" && "$3" == "6080/tcp" ]]; then
      echo "0.0.0.0:16081"
      return 0
    fi
    return 1
  }

  run get_forwarded_access_endpoint 6080
  [ "$status" -eq 0 ]
  [ "$output" = "localhost:16081" ]
}

@test "post_setup_cb3 prints default forwarded ports" {
  IP_ADDRESS="192.168.56.101"
  CONTAINER_NAME="ursim"
  DOCKER_PORT_MAP=$'6080=127.0.0.1:6080\n5900=127.0.0.1:5900'
  stub_docker_port
  run post_setup_cb3
  echo "$output"
  [ "$status" -eq 0 ]
  [[ "$output" == *"http://192.168.56.101:6080/vnc.html"* ]]
  [[ "$output" == *"NOTE: The container-IP access will only work when the browser can reach Docker's bridge network."* ]]
  [[ "$output" == *"Docker Desktop"* ]]
  [[ "$output" == *"The published VNC endpoints are shown below."* ]]
  [[ "$output" == *"override -f to bind the GUI ports (6080 and 5900) to a reachable interface."* ]]
  [[ "$output" == *"Access VNC web: http://127.0.0.1:6080/vnc.html"* ]]
  [[ "$output" == *"Access via VNC client: 127.0.0.1:5900"* ]]
}

@test "post_setup_cb3 prints custom forwarded ports" {
  IP_ADDRESS="192.168.56.101"
  CONTAINER_NAME="ursim"
  DOCKER_PORT_MAP=$'6080=0.0.0.0:16080\n5900=0.0.0.0:15900'
  stub_docker_port
  run post_setup_cb3
  echo "$output"
  [ "$status" -eq 0 ]
  [[ "$output" == *"Access VNC web: http://localhost:16080/vnc.html"* ]]
  [[ "$output" == *"Access via VNC client: localhost:15900"* ]]
}

@test "post_setup_cb3 prints bind-address forwarded endpoints" {
  IP_ADDRESS="192.168.56.101"
  CONTAINER_NAME="ursim"
  DOCKER_PORT_MAP=$'6080=192.168.1.20:16080\n5900=127.0.0.1:15900'
  stub_docker_port
  run post_setup_cb3
  echo "$output"
  [ "$status" -eq 0 ]
  [[ "$output" == *"Access VNC web: http://192.168.1.20:16080/vnc.html"* ]]
  [[ "$output" == *"Access via VNC client: 127.0.0.1:15900"* ]]
}

@test "post_setup_cb3 prints ipv6 bind-address forwarded endpoints" {
  IP_ADDRESS="192.168.56.101"
  CONTAINER_NAME="ursim"
  DOCKER_PORT_MAP=$'6080=[::1]:16080\n5900=[::1]:15900'
  stub_docker_port
  run post_setup_cb3
  echo "$output"
  [ "$status" -eq 0 ]
  [[ "$output" == *"Access VNC web: http://[::1]:16080/vnc.html"* ]]
  [[ "$output" == *"Access via VNC client: [::1]:15900"* ]]
}

@test "post_setup_cb3 omits localhost urls when forwarding disabled" {
  IP_ADDRESS="192.168.56.101"
  CONTAINER_NAME="ursim"
  DOCKER_PORT_MAP=""
  stub_docker_port
  run post_setup_cb3
  echo "$output"
  [ "$status" -eq 0 ]
  [[ "$output" == *"http://192.168.56.101:6080/vnc.html"* ]]
  [[ "$output" == *"NOTE: The container-IP access will only work when the browser can reach Docker's bridge network."* ]]
  [[ "$output" == *"Docker Desktop"* ]]
  [[ "$output" != *"The published VNC endpoints are shown below."* ]]
  [[ "$output" != *"override -f to bind the GUI ports (6080 and 5900) to a reachable interface."* ]]
  [[ "$output" != *"Access VNC web:"* ]]
  [[ "$output" != *"Access via VNC client:"* ]]
}

@test "post_setup_e-series prints custom forwarded ports" {
  IP_ADDRESS="192.168.56.101"
  CONTAINER_NAME="ursim"
  DOCKER_PORT_MAP=$'6080=0.0.0.0:16080\n5900=0.0.0.0:15900'
  stub_docker_port
  run post_setup_e-series
  echo "$output"
  [ "$status" -eq 0 ]
  [[ "$output" == *"Access VNC web: http://localhost:16080/vnc.html"* ]]
  [[ "$output" == *"Access via VNC client: localhost:15900"* ]]
}

@test "post_setup_polyscopex prints custom forwarded port" {
  IP_ADDRESS="192.168.56.101"
  CONTAINER_NAME="ursim"
  DOCKER_PORT_MAP='80=0.0.0.0:8080'
  stub_docker_port
  # Stub network-dependent helpers so we only exercise the access-URL printing.
  get_download_url_urcapx() { URCAPX_VERSION="0.0.0"; URCAPX_DOWNLOAD_URL=""; }
  curl() {
    if [[ "$*" == *"--form"* ]]; then
      return 0
    fi
    echo "200"
  }
  URCAP_STORAGE=/tmp/ursim-test-urcaps-post-setup
  mkdir -p "$URCAP_STORAGE"
  touch "$URCAP_STORAGE/external-control-0.0.0.urcapx"
  URSIM_VERSION="10.8.0"

  run post_setup_polyscopex
  echo "$output"
  [ "$status" -eq 0 ]
  [[ "$output" == *"http://192.168.56.101"* ]]
  [[ "$output" == *"Access PolyScope X: http://localhost:8080"* ]]
}

@test "post_setup_polyscopex prints default forwarded port" {
  IP_ADDRESS="192.168.56.101"
  CONTAINER_NAME="ursim"
  DOCKER_PORT_MAP='80=127.0.0.1:8000'
  stub_docker_port
  get_download_url_urcapx() { URCAPX_VERSION="0.0.0"; URCAPX_DOWNLOAD_URL=""; }
  curl() {
    if [[ "$*" == *"--form"* ]]; then
      return 0
    fi
    echo "200"
  }
  URCAP_STORAGE=/tmp/ursim-test-urcaps-post-setup
  mkdir -p "$URCAP_STORAGE"
  touch "$URCAP_STORAGE/external-control-0.0.0.urcapx"
  URSIM_VERSION="10.8.0"

  run post_setup_polyscopex
  echo "$output"
  [ "$status" -eq 0 ]
  [[ "$output" == *"NOTE: The container-IP access will only work when the browser can reach Docker's bridge network."* ]]
  [[ "$output" == *"Docker Desktop"* ]]
  [[ "$output" == *"The published PolyScope X endpoint is shown below."* ]]
  [[ "$output" == *"override -f to bind the GUI port (80) to a reachable interface."* ]]
  [[ "$output" == *"Access PolyScope X: http://127.0.0.1:8000"* ]]
}

@test "post_setup_polyscopex prints bind-address forwarded endpoint" {
  IP_ADDRESS="192.168.56.101"
  CONTAINER_NAME="ursim"
  DOCKER_PORT_MAP='80=192.168.1.20:8080'
  stub_docker_port
  get_download_url_urcapx() { URCAPX_VERSION="0.0.0"; URCAPX_DOWNLOAD_URL=""; }
  curl() {
    if [[ "$*" == *"--form"* ]]; then
      return 0
    fi
    echo "200"
  }
  URCAP_STORAGE=/tmp/ursim-test-urcaps-post-setup
  mkdir -p "$URCAP_STORAGE"
  touch "$URCAP_STORAGE/external-control-0.0.0.urcapx"
  URSIM_VERSION="10.8.0"

  run post_setup_polyscopex
  echo "$output"
  [ "$status" -eq 0 ]
  [[ "$output" == *"Access PolyScope X: http://192.168.1.20:8080"* ]]
  [[ "$output" != *"Access PolyScope X: http://localhost:8080"* ]]
}

@test "post_setup_polyscopex prints ipv6 bind-address forwarded endpoint" {
  IP_ADDRESS="192.168.56.101"
  CONTAINER_NAME="ursim"
  DOCKER_PORT_MAP='80=[::1]:8080'
  stub_docker_port
  get_download_url_urcapx() { URCAPX_VERSION="0.0.0"; URCAPX_DOWNLOAD_URL=""; }
  curl() {
    if [[ "$*" == *"--form"* ]]; then
      return 0
    fi
    echo "200"
  }
  URCAP_STORAGE=/tmp/ursim-test-urcaps-post-setup
  mkdir -p "$URCAP_STORAGE"
  touch "$URCAP_STORAGE/external-control-0.0.0.urcapx"
  URSIM_VERSION="10.8.0"

  run post_setup_polyscopex
  echo "$output"
  [ "$status" -eq 0 ]
  [[ "$output" == *"Access PolyScope X: http://[::1]:8080"* ]]
}

@test "post_setup_polyscopex omits localhost url when forwarding disabled" {
  IP_ADDRESS="192.168.56.101"
  CONTAINER_NAME="ursim"
  DOCKER_PORT_MAP=""
  stub_docker_port
  get_download_url_urcapx() { URCAPX_VERSION="0.0.0"; URCAPX_DOWNLOAD_URL=""; }
  curl() {
    if [[ "$*" == *"--form"* ]]; then
      return 0
    fi
    echo "200"
  }
  URCAP_STORAGE=/tmp/ursim-test-urcaps-post-setup
  mkdir -p "$URCAP_STORAGE"
  touch "$URCAP_STORAGE/external-control-0.0.0.urcapx"
  URSIM_VERSION="10.8.0"

  run post_setup_polyscopex
  echo "$output"
  [ "$status" -eq 0 ]
  [[ "$output" == *"http://192.168.56.101"* ]]
  [[ "$output" == *"NOTE: The container-IP access will only work when the browser can reach Docker's bridge network."* ]]
  [[ "$output" == *"Docker Desktop"* ]]
  [[ "$output" != *"The published PolyScope X endpoint is shown below."* ]]
  [[ "$output" != *"override -f to bind the GUI port (80) to a reachable interface."* ]]
  [[ "$output" != *"Access PolyScope X: http://localhost:"* ]]
  [[ "$output" != *"Access PolyScope X: http://192."* ]]
}

@test "post_setup_polyscopex uses forwarded endpoint for http calls" {
  IP_ADDRESS="192.168.56.101"
  CONTAINER_NAME="ursim"
  DOCKER_PORT_MAP='80=127.0.0.1:8000'
  stub_docker_port
  get_download_url_urcapx() { URCAPX_VERSION="0.0.0"; URCAPX_DOWNLOAD_URL=""; }
  CURL_LOG=$(mktemp)
  curl() {
    printf '%s\n' "$*" >> "$CURL_LOG"
    if [[ "$*" == *"--form"* ]]; then
      return 0
    fi
    echo "200"
  }
  URCAP_STORAGE=/tmp/ursim-test-urcaps-post-setup
  mkdir -p "$URCAP_STORAGE"
  touch "$URCAP_STORAGE/external-control-0.0.0.urcapx"
  URSIM_VERSION="10.8.0"

  run post_setup_polyscopex
  echo "$output"
  echo "curl log:"; cat "$CURL_LOG"
  [ "$status" -eq 0 ]
  grep -F "http://127.0.0.1:8000/universal-robots/urservice/api/v1/urcaps" "$CURL_LOG"
  ! grep -F "http://192.168.56.101/universal-robots/urservice/api/v1/urcaps" "$CURL_LOG"
  rm -f "$CURL_LOG"
}

@test "post_setup_polyscopex falls back to IP_ADDRESS for http calls when unpublished" {
  IP_ADDRESS="192.168.56.101"
  CONTAINER_NAME="ursim"
  DOCKER_PORT_MAP=""
  stub_docker_port
  get_download_url_urcapx() { URCAPX_VERSION="0.0.0"; URCAPX_DOWNLOAD_URL=""; }
  CURL_LOG=$(mktemp)
  curl() {
    printf '%s\n' "$*" >> "$CURL_LOG"
    if [[ "$*" == *"--form"* ]]; then
      return 0
    fi
    echo "200"
  }
  URCAP_STORAGE=/tmp/ursim-test-urcaps-post-setup
  mkdir -p "$URCAP_STORAGE"
  touch "$URCAP_STORAGE/external-control-0.0.0.urcapx"
  URSIM_VERSION="10.8.0"

  run post_setup_polyscopex
  echo "$output"
  echo "curl log:"; cat "$CURL_LOG"
  [ "$status" -eq 0 ]
  grep -F "http://192.168.56.101/universal-robots/urservice/api/v1/urcaps" "$CURL_LOG"
  rm -f "$CURL_LOG"
}

@test "default network is ursim_net for all series" {
  for version in 3.14.3 5.21.0 10.7.0; do
    run main -t -v $version
    echo "$output"
    [ $status -eq 0 ]
    docker_line=$(echo "$output" | tail -n1)
    [[ "$docker_line" == *"--net ursim_net --ip 192.168.56.101"* ]]
    [[ "$docker_line" != *"--net host"* ]]
  done
}

@test "host network uses --net host without ursim_net for all series" {
  DOCKER_LOG=$(mktemp)
  docker() {
    printf '%s\n' "$*" >> "$DOCKER_LOG"
    return 1
  }
  for version in 3.14.3 5.21.0 10.7.0; do
    run main -t -H -v $version
    echo "$output"
    [ $status -eq 0 ]
    docker_line=$(echo "$output" | tail -n1)
    [[ "$docker_line" == *"--net host"* ]]
    [[ "$docker_line" != *"--ip"* ]]
    [[ "$docker_line" != *"ursim_net"* ]]
    [[ ! "$docker_line" =~ $port_forwarding_regex ]]
  done
  echo "docker log:"; cat "$DOCKER_LOG"
  [ -z "$(grep -F "network" "$DOCKER_LOG")" ]
  rm -f "$DOCKER_LOG"
}

@test "host network rejects an explicit ip address" {
  run main -t -H -i 10.0.0.5
  echo "$output"
  [ $status -eq 1 ]
  [[ "$output" == *"-i cannot be combined with -H"* ]]
}

@test "host network ignores port forwarding with a warning" {
  run main -t -H -f "-p 1234:1234"
  echo "$output"
  [ $status -eq 0 ]
  [[ "$output" == *"Warning: -f is ignored with -H"* ]]
  docker_line=$(echo "$output" | tail -n1)
  [[ "$docker_line" == *"--net host"* ]]
  [[ "$docker_line" != *"-p 1234:1234"* ]]
}

@test "host network with disabled port forwarding does not warn" {
  run main -t -H -f DISABLED
  echo "$output"
  [ $status -eq 0 ]
  [[ "$output" != *"Warning: -f is ignored with -H"* ]]
  [[ "$output" != *"Port forwarding disabled"* ]]
}

@test "help documents host network option" {
  run main -h
  [ $status -eq 0 ]
  [[ "$output" == *"-H "* ]]
  [[ "$output" == *"--net host"* ]]
}

@test "post_setup_cb3 prints localhost urls in host network mode" {
  HOST_NETWORK=true
  IP_ADDRESS="192.168.56.101"
  CONTAINER_NAME="ursim"
  docker() { return 1; }
  run post_setup_cb3
  echo "$output"
  [ "$status" -eq 0 ]
  [[ "$output" == *"http://127.0.0.1:6080/vnc.html"* ]]
  [[ "$output" == *"127.0.0.1:5900"* ]]
  [[ "$output" != *"192.168.56.101"* ]]
  [[ "$output" != *"Docker's bridge network"* ]]
}

@test "post_setup_polyscopex uses localhost port 80 in host network mode" {
  HOST_NETWORK=true
  IP_ADDRESS="192.168.56.101"
  CONTAINER_NAME="ursim"
  DOCKER_PORT_MAP='80=127.0.0.1:8000'
  stub_docker_port
  get_download_url_urcapx() { URCAPX_VERSION="0.0.0"; URCAPX_DOWNLOAD_URL=""; }
  CURL_LOG=$(mktemp)
  curl() {
    printf '%s\n' "$*" >> "$CURL_LOG"
    if [[ "$*" == *"--form"* ]]; then
      return 0
    fi
    echo "200"
  }
  URCAP_STORAGE=/tmp/ursim-test-urcaps-post-setup
  mkdir -p "$URCAP_STORAGE"
  touch "$URCAP_STORAGE/external-control-0.0.0.urcapx"
  URSIM_VERSION="10.8.0"

  run post_setup_polyscopex
  echo "$output"
  echo "curl log:"; cat "$CURL_LOG"
  [ "$status" -eq 0 ]
  [[ "$output" == *"http://127.0.0.1"* ]]
  [[ "$output" != *"192.168.56.101"* ]]
  [[ "$output" != *"Docker's bridge network"* ]]
  grep -F "http://127.0.0.1/universal-robots/urservice/api/v1/urcaps" "$CURL_LOG"
  [ -z "$(grep -F ":8000" "$CURL_LOG")" ]
  rm -f "$CURL_LOG"
}

@test "default_container_name" {
  run main -t
  echo "$output"
  [ $status -eq 0 ]
  container_name=$(echo "$output" | tail -n -1 | grep -o -E -- "--name[[:space:]][[:alnum:]_-]+" | cut -d " " -f2)
  [ "$container_name" = "ursim" ]
}

@test "setting_container_name_cb3" {
  run main -t -n "ursim_test" -v 3.14.3
  echo "$output"
  [ $status -eq 0 ]
  container_name=$(echo "$output" | tail -n -1 | grep -o -E -- "--name[[:space:]][[:alnum:]_-]+" | cut -d " " -f2)
  [ "$container_name" = "ursim_test" ]
}

@test "setting_container_name_e-series" {
  run main -t -n "ursim_test" -v 5.21.0
  echo "$output"
  [ $status -eq 0 ]
  container_name=$(echo "$output" | tail -n -1 | grep -o -E -- "--name[[:space:]][[:alnum:]_-]+" | cut -d " " -f2)
  [ "$container_name" = "ursim_test" ]
}

@test "setting_container_name_polyscopex" {
  run main -t -n "ursim_test" -v 10.7.0
  echo "$output"
  [ $status -eq 0 ]
  container_name=$(echo "$output" | tail -n -1 | grep -o -E -- "--name[[:space:]][[:alnum:]_-]+" | cut -d " " -f2)
  [ "$container_name" = "ursim_test" ]
}

@test "catch_unknown_parameters" {
  run main -t -x
  echo "$output"
  [ $status -eq 1 ]
}

@test "not_detached_by_default" {
  test_input_handling
  [ "$DETACHED" = "false" ]
}

@test "setting_detached_argument" {
  test_input_handling -d
  [ "$DETACHED" = "true" ]
}

@test "successful_validate_parameters" {
  URSIM_VERSION="5.21.0"
  ROBOT_MODEL="ur10e"
  ROBOT_SERIES="e-series"

  validate_parameters
}

@test "successful_validate_parameters_latest_e" {
  URSIM_VERSION="latest"
  ROBOT_MODEL="ur10e"
  ROBOT_SERIES="e-series"

  validate_parameters
}

@test "validate_parameters_on_invalid_model_fails_e" {
  URSIM_VERSION="latest"
  ROBOT_MODEL="ur10"
  ROBOT_SERIES="e-series"

  run validate_parameters
  [ $status -eq 1 ]
}

@test "successful_validate_parameters_latest_cb3" {
  URSIM_VERSION="latest"
  ROBOT_MODEL="ur10"
  ROBOT_SERIES="cb3"

  validate_parameters
}

@test "validate_parameters_on_invalid_model_fails_cb3" {
  URSIM_VERSION="latest"
  ROBOT_MODEL="ur103"
  ROBOT_SERIES="cb3"

  run validate_parameters
  [ $status -eq 1 ]
}

@test "validate_parameters_on_invalid_version_fails" {
  URSIM_VERSION="foobar"
  ROBOT_MODEL="ur10e"
  ROBOT_SERIES="e-series"

  run validate_parameters
  [ $status -eq 1 ]
}

@test "validate_parameters_on_invalid_model_fails" {

  URSIM_VERSION="5.21.0"
  ROBOT_MODEL="ur10"
  ROBOT_SERIES="e-series"
  run validate_parameters
  [ $status -eq 1 ]

}

@test "prompt_urcap_update accepts yes" {
  URCAP_STORAGE=/tmp/ursim-test-urcaps
  URCAP_PROMPT_TIMEOUT=5
  run prompt_urcap_update "1.0.5" <<< "y"
  echo "$output"
  [ "$status" -eq 0 ]
}

@test "prompt_urcap_update rejects no" {
  URCAP_STORAGE=/tmp/ursim-test-urcaps
  URCAP_PROMPT_TIMEOUT=5
  run prompt_urcap_update "1.0.5" <<< "n"
  echo "$output"
  [ "$status" -eq 1 ]
}

@test "prompt_urcap_update rejects empty answer" {
  URCAP_STORAGE=/tmp/ursim-test-urcaps
  URCAP_PROMPT_TIMEOUT=5
  run prompt_urcap_update "1.0.5" <<< ""
  echo "$output"
  [ "$status" -eq 1 ]
}

@test "prompt_urcap_update times out when no input is provided" {
  URCAP_STORAGE=/tmp/ursim-test-urcaps
  URCAP_PROMPT_TIMEOUT=1
  # Feed a stdin source that never produces a line before the timeout elapses.
  run prompt_urcap_update "1.0.5" < <(sleep 3)
  echo "$output"
  [ "$status" -eq 1 ]
  [[ "$output" == *"No answer within 1s"* ]]
}

@test "prompt_urcap_update honours URCAP_PROMPT_TIMEOUT in prompt text" {
  URCAP_STORAGE=/tmp/ursim-test-urcaps
  URCAP_PROMPT_TIMEOUT=7
  run prompt_urcap_update "1.0.5" <<< "n"
  echo "$output"
  [ "$status" -eq 1 ]
  [[ "$output" == *"auto-N in 7s"* ]]
}

@test "no_urcap_present_triggers_download" {
  URCAP_STORAGE=/tmp/ursim-test-urcaps
  rm -rf "$URCAP_STORAGE"
  mkdir -p "$URCAP_STORAGE"
  URCAP_VERSION="latest"
  get_download_url_urcap "$URCAP_VERSION"
  run main -t -u ${URCAP_STORAGE}
  echo "$output"
  [ "$status" -eq 0 ]
  [ -f "$URCAP_STORAGE/externalcontrol-$URCAP_VERSION.jar" ]
}

@test "Existing URCap with answering no doesn't trigger download" {
  URCAP_STORAGE=/tmp/ursim-test-urcaps
  rm -rf "$URCAP_STORAGE"
  mkdir -p "$URCAP_STORAGE"
  URCAP_VERSION="latest"
  get_download_url_urcap "$URCAP_VERSION"
  touch "$URCAP_STORAGE/externalcontrol-0.0.1.jar"
  run main -t -u ${URCAP_STORAGE} <<< "n"
  echo "$output"
  [ "$status" -eq 0 ]
  [ ! -f "$URCAP_STORAGE/externalcontrol-$URCAP_VERSION.jar" ]
  [ -f "$URCAP_STORAGE/externalcontrol-0.0.1.jar" ]
}

@test "Existing URCap with answering yes does trigger download" {
  URCAP_STORAGE=/tmp/ursim-test-urcaps
  rm -rf "$URCAP_STORAGE"
  mkdir -p "$URCAP_STORAGE"
  URCAP_VERSION="latest"
  get_download_url_urcap "$URCAP_VERSION"
  touch "$URCAP_STORAGE/externalcontrol-0.0.1.jar"
  run main -t -u ${URCAP_STORAGE} <<< "y"
  echo "$output"
  [ "$status" -eq 0 ]
  [ -f "$URCAP_STORAGE/externalcontrol-$URCAP_VERSION.jar" ]
  [ ! -f "$URCAP_STORAGE/externalcontrol-0.0.1.jar" ]
}
