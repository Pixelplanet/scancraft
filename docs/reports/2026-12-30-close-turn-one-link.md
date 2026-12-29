# Checking isolated loop errors

## Frozen acceptance rule

Your seeds 0, 11, 29 and 53 are the ones to work with. **Seeds 7, 17, 41 and 71 are held out:** run them once, with the finished version, and report them whatever they say. All of them for C3, XC and XCs; for the rest as recorded.

1. C3, XC, XCs, each held-out seed: 95 % error at most 0.7 times what it was, and at most 0.8, 1.4 and 1.3 mm. Median and worst picture not worse than before.
2. In all runs of C3, XC, XCs together: no picture that the correction itself made worse by more than 1 mm.
3. The gain stays: on each of the twelve old runs the median and the 95 % error at most 10 % above those of 17d52a3c.
4. Every pass that was left alone before (C2, C60, the Feature passes, the interrupted ones, HC2, HF1) is left alone to the last bit, or corrected and not worse (0.05 mm at the median, 0.1 mm at 95 %).
5. HC1 and HF2 (handheld, no reference): the comparison of your report again, distance and scatter at most 5 % worse.
6. Simulator: `ap_four_states` and `ap_random_20` as before or better, none with repeating print changed. Add a scene with one planted wrong loop beside right ones: it must fail on 17d52a3c.
7. At most 60 seconds and 1 GB for 1 000 stored pictures.

Do not move a limit until a pass gets through. If one is not met, say which and stop after part 1.
