# SPDX-License-Identifier: GPL-2.0-only
"""F21 module selection for Kleaf."""

def f21_module(path):
    """The F21 links rfkill into Image alongside cfg80211."""
    return None if path == "net/rfkill/rfkill.ko" else path
