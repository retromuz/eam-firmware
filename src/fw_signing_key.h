// Public key for SD-card firmware updates (scripts/make_release.py keygen).
// The matching private key stays on the release computer, never in git.
#pragma once
static const char FW_SIGNING_PUBLIC_KEY[] =
    "-----BEGIN PUBLIC KEY-----\n"
    "MFkwEwYHKoZIzj0CAQYIKoZIzj0DAQcDQgAEWGyJhL64CvrwmuzAPy3u1bkMAiSL\n"
    "W79lnwlm/eS//TngpxmrijFVk6Y9jNJCk1RxvAl0YelH9CWmchkosFlTrw==\n"
    "-----END PUBLIC KEY-----\n";
