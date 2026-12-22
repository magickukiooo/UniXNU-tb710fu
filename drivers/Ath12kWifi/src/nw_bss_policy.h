/* Include after cfg80211/core.h and nw_scan_policy.h. Call with bss_lock
 * held. Mirror the pinned __cfg80211_get_bss() for a normal ESS station;
 * cfg80211 still owns the final SSID/BSSID lookup and the reference. */
#ifndef NW_BSS_POLICY_H
#define NW_BSS_POLICY_H

enum nw_bss_skip {
  NW_BSS_CHANNEL = 1, NW_BSS_TYPE = 2, NW_BSS_USE = 4,
  NW_BSS_EXPIRED = 8, NW_BSS_ADDRESS = 16,
};

static inline unsigned nw_bss_skip_reasons(const struct cfg80211_internal_bss *entry,
                                           unsigned long now) {
  const struct cfg80211_bss *bss = &entry->pub;
  unsigned reasons = 0;
  if (!bss->channel || !nw_scan_channel_usable(bss->channel)) reasons |= NW_BSS_CHANNEL;
  if ((bss->capability & (WLAN_CAPABILITY_ESS | WLAN_CAPABILITY_IBSS)) != WLAN_CAPABILITY_ESS)
    reasons |= NW_BSS_TYPE;
  if (!(bss->use_for & NL80211_BSS_USE_FOR_NORMAL)) reasons |= NW_BSS_USE;
  if (time_after(now, entry->ts + 30 * HZ) && !atomic_read(&entry->hold)) reasons |= NW_BSS_EXPIRED;
  if (!is_valid_ether_addr(bss->bssid)) reasons |= NW_BSS_ADDRESS;
  return reasons;
}
#endif
