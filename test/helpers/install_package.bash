# shellcheck shell=bash
#
# Runs ci/install-package.sh against a stub `docker` that plays the container: every `docker exec` command runs
# locally in a clean environment, with the variables the script gave `docker run -e`, and with stub `tue-get`, `git` and
# `sudo` on PATH. The stub `tue-get` records its arguments, one call per line, so a test can check which branches each
# `tue-get install` run would try.

TUE_INSTALL_PACKAGE_REPO_ROOT="$( cd "${BATS_TEST_DIRNAME}/.." && pwd )"

function tue_install_package_setup
{
    TUE_TEST_HOST_BIN="${BATS_TEST_TMPDIR}/host-bin"
    TUE_TEST_CONTAINER_BIN="${BATS_TEST_TMPDIR}/container-bin"
    TUE_TEST_CONTAINER_HOME="${BATS_TEST_TMPDIR}/container-home"
    TUE_TEST_HOST_HOME="${BATS_TEST_TMPDIR}/host-home"
    TUE_TEST_DOCKER_RUN_ENV="${BATS_TEST_TMPDIR}/docker-run-env"
    TUE_TEST_TUE_GET_LOG="${BATS_TEST_TMPDIR}/tue-get.log"
    mkdir -p "${TUE_TEST_HOST_BIN}" "${TUE_TEST_CONTAINER_BIN}" "${TUE_TEST_CONTAINER_HOME}" "${TUE_TEST_HOST_HOME}"
    touch "${TUE_TEST_CONTAINER_HOME}/.bashrc" "${TUE_TEST_TUE_GET_LOG}"

    cat > "${TUE_TEST_HOST_BIN}/docker" << 'EOF'
#! /usr/bin/env bash
cmd="$1"
shift
case "${cmd}" in
    run )
        # Remember the -e variables of the container, NUL separated, for the exec calls
        : > "${TUE_TEST_DOCKER_RUN_ENV}"
        while [[ $# -gt 0 ]]
        do
            [[ "$1" == "-e" ]] && { printf '%s\0' "$2" >> "${TUE_TEST_DOCKER_RUN_ENV}"; shift; }
            shift
        done ;;
    exec )
        exec_env=()
        while [[ "$1" == -* ]]
        do
            [[ "$1" == "-e" ]] && { exec_env+=("$2"); shift; }
            shift
        done
        shift  # container name
        run_env=()
        [[ -f "${TUE_TEST_DOCKER_RUN_ENV}" ]] && mapfile -d '' run_env < "${TUE_TEST_DOCKER_RUN_ENV}"
        exec env -i HOME="${TUE_TEST_CONTAINER_HOME}" PATH="${TUE_TEST_CONTAINER_BIN}:/usr/bin:/bin" \
            TUE_TEST_TUE_GET_LOG="${TUE_TEST_TUE_GET_LOG}" "${run_env[@]}" "${exec_env[@]}" "$@" ;;
esac
exit 0
EOF

    cat > "${TUE_TEST_CONTAINER_BIN}/tue-get" << 'EOF'
#! /usr/bin/env bash
echo "$*" >> "${TUE_TEST_TUE_GET_LOG}"
EOF

    local cmd
    for cmd in git sudo
    do
        printf '#! /usr/bin/env bash\nexit 0\n' > "${TUE_TEST_CONTAINER_BIN}/${cmd}"
    done
    chmod +x "${TUE_TEST_HOST_BIN}/docker" "${TUE_TEST_CONTAINER_BIN}"/*

    # What the stub docker needs to know, passed through the clean environment of the script under test
    TUE_TEST_STUB_ENV=("TUE_TEST_CONTAINER_BIN=${TUE_TEST_CONTAINER_BIN}"
                       "TUE_TEST_CONTAINER_HOME=${TUE_TEST_CONTAINER_HOME}"
                       "TUE_TEST_DOCKER_RUN_ENV=${TUE_TEST_DOCKER_RUN_ENV}"
                       "TUE_TEST_TUE_GET_LOG=${TUE_TEST_TUE_GET_LOG}")
}

# Run ci/install-package.sh for package 'pkg' at commit 'abc123' in a clean CI environment, with the extra arguments
# given. Sets bats' status and output; the tue-get calls are in TUE_TEST_TUE_GET_CALLS afterwards.
function tue_install_package_run
{
    run env -i HOME="${TUE_TEST_HOST_HOME}" PATH="${TUE_TEST_HOST_BIN}:${PATH}" CI=true "${TUE_TEST_STUB_ENV[@]}" \
        bash "${TUE_INSTALL_PACKAGE_REPO_ROOT}/ci/install-package.sh" --package=pkg --commit=abc123 "$@"
    # shellcheck disable=SC2034  # read by the tests
    mapfile -t TUE_TEST_TUE_GET_CALLS < "${TUE_TEST_TUE_GET_LOG}"
}
