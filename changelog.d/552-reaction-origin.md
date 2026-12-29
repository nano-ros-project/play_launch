- **Added:** a reported fault's reaction is also linked through its
  data-age origin, so a reaction that a node on the way stamps fresh is
  judged instead of left unverified. A link through a sampled hop is an
  estimate: EXCEEDS is an error, a fit is `reaction-estimated`, logged and
  not a pass. A sink silent through the window is now a violation even
  when the fault's message carried no stamp (#552).
