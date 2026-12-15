load helpers/install_package

setup() {
    tue_install_package_setup
}

@test "push: a feature branch is tried in the first install already" {
    tue_install_package_run --branch=feature --pullrequest=false
    [[ "${status}" -eq 0 ]]
    [[ "${TUE_TEST_TUE_GET_CALLS[0]}" == "install ros-pkg --no-ros-deps --try-branch=feature" ]]
}

@test "push: on the default branch no branch is tried" {
    tue_install_package_run --branch= --pullrequest=false
    [[ "${status}" -eq 0 ]]
    [[ "${TUE_TEST_TUE_GET_CALLS[0]}" == "install ros-pkg --no-ros-deps" ]]
    [[ "${TUE_TEST_TUE_GET_CALLS[1]}" == "install ros-pkg --test-depend" ]]
}

@test "pull request: into the default branch, only the merged pull request is tried" {
    tue_install_package_run --branch= --pullrequest=42
    [[ "${status}" -eq 0 ]]
    [[ "${TUE_TEST_TUE_GET_CALLS[0]}" == "install ros-pkg --no-ros-deps" ]]
    [[ "${TUE_TEST_TUE_GET_CALLS[1]}" == "install ros-pkg --test-depend --try-branch=PULLREQUEST" ]]
}

@test "pull request: into another branch, that branch is tried in both installs" {
    tue_install_package_run --branch=release --pullrequest=42
    [[ "${status}" -eq 0 ]]
    [[ "${TUE_TEST_TUE_GET_CALLS[0]}" == "install ros-pkg --no-ros-deps --try-branch=release" ]]
    local expected="install ros-pkg --test-depend --try-branch=release --try-branch=PULLREQUEST"
    [[ "${TUE_TEST_TUE_GET_CALLS[1]}" == "${expected}" ]]
}

@test "push: the branch is tried before the default branch input" {
    tue_install_package_run --branch=feature --default-branch=ros2 --pullrequest=false
    [[ "${status}" -eq 0 ]]
    [[ "${TUE_TEST_TUE_GET_CALLS[0]}" == "install ros-pkg --no-ros-deps --try-branch=ros2 --try-branch=feature" ]]
    [[ "${TUE_TEST_TUE_GET_CALLS[1]}" == "install ros-pkg --test-depend --try-branch=ros2 --try-branch=feature" ]]
}

@test "pull request: the merged pull request and the branch are tried before the default branch input" {
    tue_install_package_run --branch=release --default-branch=ros2 --pullrequest=42
    [[ "${status}" -eq 0 ]]
    [[ "${TUE_TEST_TUE_GET_CALLS[0]}" == "install ros-pkg --no-ros-deps --try-branch=ros2 --try-branch=release" ]]
    local expected="install ros-pkg --test-depend --try-branch=ros2 --try-branch=release --try-branch=PULLREQUEST"
    [[ "${TUE_TEST_TUE_GET_CALLS[1]}" == "${expected}" ]]
}

@test "push: the branch name is passed on as data, never run as shell code" {
    # shellcheck disable=SC2016
    tue_install_package_run '--branch=x$(touch pwned);touch pwned' --pullrequest=false
    [[ "${status}" -eq 0 ]]
    [[ ! -e "${TUE_TEST_CONTAINER_HOME}/pwned" && ! -e "${TUE_TEST_HOST_HOME}/pwned" && ! -e pwned ]]
    # shellcheck disable=SC2016
    [[ "${TUE_TEST_TUE_GET_CALLS[0]}" == 'install ros-pkg --no-ros-deps --try-branch=x$(touch pwned);touch pwned' ]]
}
