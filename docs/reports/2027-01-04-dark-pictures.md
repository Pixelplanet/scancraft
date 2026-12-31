# Dark pictures on a turntable

## Good enough (copy into the report and commit before the first number)

1. The ten good passes and `turn1`, `turn2`: no tracked frame fewer, median and 95 % error against the stickers never more than 5 % worse than `agent/next-0103`.
2. `dec15a3` and `dec15a4`: either the turn is followed (median error against the stickers below 3 mm), or at most 5 seconds of wrongly placed frames stay in the pass and the user is told why.
3. The simulator tests of Color, Feature, the notice and the still rule stay green without changed limits.
4. At most 3 ms more per picture at the median.
Do not move a limit until a pass gets through. If one is not met, say which.
