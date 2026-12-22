/* Host-only test: no Linux headers, radio or firmware needed. */
#include <assert.h>
#include <stdbool.h>
#include <errno.h>
#include <stdint.h>
#include <stdio.h>

enum { NL80211_BAND_2GHZ, NL80211_BAND_5GHZ, NL80211_BAND_6GHZ };
enum { IEEE80211_CHAN_DISABLED = 1, IEEE80211_CHAN_NO_20MHZ = 2,
       IEEE80211_CHAN_NO_IR = 4, IEEE80211_CHAN_RADAR = 8 };
struct ieee80211_channel { unsigned band, center_freq, flags; };
#include "../src/nw_scan_policy.h"

static int submit(void *context, unsigned radio) {
  unsigned *attempts = context;
  assert(radio < 3);
  attempts[radio]++;
  return radio == 1 && attempts[radio] < 3 ? -EIO : 0;
}

int main(void) {
  const uint32_t cn[] = {2412, 2457, 2472, 5180, 5200, 5220, 5240, 5260, 5280,
                         5300, 5320, 5745, 5765, 5785, 5805, 5825, 5955};
  struct nw_scan_list_info info = nw_scan_list_info_get(cn, sizeof(cn) / sizeof(cn[0]));
  assert(info.band5 == 13 && info.ch157 == 1);
  info = nw_scan_list_info_get(cn, 11);
  assert(info.band5 == 8 && info.ch157 == 0);
  assert(!nw_scan_list_info_get(NULL, 0).band5);
  const struct ieee80211_channel channels[] = {
    {NL80211_BAND_2GHZ, 2412, 0}, {NL80211_BAND_5GHZ, 5785, IEEE80211_CHAN_NO_IR},
    {NL80211_BAND_5GHZ, 5260, IEEE80211_CHAN_RADAR}, {NL80211_BAND_6GHZ, 5955, 0},
    {NL80211_BAND_5GHZ, 5805, IEEE80211_CHAN_DISABLED}, {NL80211_BAND_5GHZ, 5825, IEEE80211_CHAN_NO_20MHZ}
  };
  unsigned usable = 0, passive = 0;
  for (unsigned i = 0; i < sizeof(channels) / sizeof(channels[0]); i++) {
    if (!nw_scan_channel_usable(&channels[i])) continue;
    usable++;
    if (nw_scan_passive_only(&channels[i])) passive++;
  }
  assert(usable == 3 && passive == 2 && nw_scan_passive_only(&channels[1]));
  struct nw_scan_sync state = {0};
  unsigned attempts[3] = {0};
  assert(nw_scan_sync_radios(&state, 0, submit, attempts) == -EINVAL);
  assert(nw_scan_sync_radios(&state, 33, submit, attempts) == -EINVAL);
  assert(nw_scan_sync_radios(&state, 3, submit, attempts) == -EIO);
  assert(nw_scan_sync_radios(&state, 3, submit, attempts) == -EIO);
  assert(!nw_scan_sync_radios(&state, 3, submit, attempts));
  assert(!nw_scan_sync_radios(&state, 3, submit, attempts));
  assert(attempts[0] == 1 && attempts[1] == 3 && attempts[2] == 1);
  for (unsigned n = 0; n < 3; n++) {
    nw_scan_reset(&state);
    assert(!nw_scan_sync_radios(&state, 3, submit, attempts));
    assert(attempts[0] == 2 + n && attempts[1] == 4 + n && attempts[2] == 2 + n);
  }
  assert(!nw_scan_sync_radios(&state, 1, submit, attempts));
  assert(attempts[0] == 5 && attempts[1] == 6 && attempts[2] == 4);
  puts("scan policy: radio failures, retry, resets, topology and channel flags passed");
  return 0;
}
