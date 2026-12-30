package zhujiang.device.home

import chisel3._

object HomePrefetchProbePolicy {
  // Busy is a conservative filter, not a reason to bypass a possibly stale hit.
  def shouldFilter(llcHit: Bool, sfHit: Bool, busy: Bool): Bool = llcHit || sfHit || busy
}
