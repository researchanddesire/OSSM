#pragma once

// The release whose ble_hs_flow.c this project's copy was compared with.
#define NIMBLE_CPP_VERSION_VAL(major, minor, patch) \
    (((major) << 16) | ((minor) << 8) | (patch))
#define NIMBLE_CPP_VERSION NIMBLE_CPP_VERSION_VAL(2, 6, 0)
