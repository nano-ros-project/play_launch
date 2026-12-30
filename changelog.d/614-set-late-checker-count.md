- **Fixed:** a timer its executor sets late was stated in a certificate
  with the lateness `check` computes, which may count a message's load by
  its sender's runs, where ros-contract's checker counts the same work by
  its stated jitters and can find more. The checker refused that case,
  and with the next entry's defect no bound of the plan read as proved. Such a timer's CPU
  now writes no case and names why. Found by the generated-systems
  differential (#34).
- **Fixed:** `check` read ros-contract's checker as having answered nothing
  when it refused any one case, though the checker decodes each case alone
  and answers every other one (exiting 1 and naming each refusal). Every
  line is read now: a refused case fails only its own claims, and only a
  crash, a signal or an exit with no refusal named is "not checked".
