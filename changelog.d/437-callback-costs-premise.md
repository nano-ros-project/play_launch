- **Added:** `premises.json` records `callback_costs`, node by node: held
  where every callback of a real-time node ran within the execution time
  the response-time analysis charges it, failed where one ran over it, and
  unknown where the run cannot show it (interception off, a callback
  judged against another figure, a timer or path subscription that did not
  run, lost events). `check --explain --against` requires it: a proved
  bound stays backed only where every node it rests on held (those that
  can run on its CPUs, and transitively the producers that release into
  them), and a run recorded before this premise backs no bound (#437).
