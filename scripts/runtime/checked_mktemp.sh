# checked_mktemp sets CHECKED_MKTEMP_PATH; check its status before using that path in the same shell.
checked_mktemp() {
    local checked_status
    if CHECKED_MKTEMP_PATH=$(mktemp "$@"); then
        if [ -z "$CHECKED_MKTEMP_PATH" ]; then
            printf '%s\n' "[checked_mktemp] $0: allocation returned an empty path; refusing to continue" >&2
            return 1
        fi
    else
        checked_status=$?
        printf '%s\n' "[checked_mktemp] $0: allocation failed (status $checked_status, TMPDIR=${TMPDIR:-/tmp}, arguments: $*); refusing to continue" >&2
        return "$checked_status"
    fi
}
