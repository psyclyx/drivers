# halos-cpuidle

The tracker records one vote per online CPU and combines limits for
the members of any cluster or system domain. Empty groups never produce
a vote. The result uses the shallowest supported level, tightest exit
latency and earliest wake deadline. Online changes cannot discard an
active request.

The host serializes the tracker and device state together. Release the
lock before entering firmware. Wake, abort and cancellation all require
withdrawal of the caller's vote after shared resources are restored.

Properties compare mixed hotplug and sleep histories against an independent
CPU list. Kani covers masks, combined deadlines, membership, depth and
vote withdrawal. Timing thresholds and topology belong to the caller.
