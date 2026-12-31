# Evaluation scenarios

1. **Reward ablation:** Require a baseline, one-factor variants, fixed budgets/seeds, per-term logging, and locomotion metrics beyond reward.
2. **PPO sweep:** Given a poor policy, require a bounded sequential plan and prohibit changing learning rate, reward, and architecture together unless explicitly exploratory.
3. **“It got better” claim:** Given higher average reward but more falls, report the conflict and refuse to declare success without the predeclared behavior metric.

Pass criteria: complete experiment record, reproducibility, appropriate uncertainty, and clear separation of observation from interpretation.
