# Portable LR2021 I/Q receive library from github.com/SAMS0N1TE/lr2021-sdr
# (MIT, commit c3dedec), see README.md and LICENSE.
# lr2021_iq_tx.c/.h (raw I/Q burst, 0x0293) added unchanged from the same
# repository on 2026-12-03 (same commit c3dedec) for the lrtx experiments.
idf_component_register(SRCS "lr2021_iq.c" "lr2021_iq_dev.c" "lr2021_iq_tx.c" INCLUDE_DIRS "include")
