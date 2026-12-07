# Git-ідентичності

Звірено локальні commit/tree з remote refs. Перший коміт валідатора підтверджено через ancestry опублікованої fix-гілки.

| Матеріал | Commit | Tree | Remote branch |
|---|---|---|---|
| Попередній handoff | [`b9141b5efd3e9343e5c51a1b8a74b7de0191cf2c`](https://github.com/ok-ucu/gnss-denied-uav-navigation/commit/b9141b5efd3e9343e5c51a1b8a74b7de0191cf2c) | `74f70bec391a49eed8e9c84f764bf52dd8e5793d` | `handoff/legacy-phase1-author-final-20261206` |
| Авторський gate | [`f720b8106284b445fc946ab4b077f8db96a408a2`](https://github.com/ok-ucu/gnss-denied-uav-navigation/commit/f720b8106284b445fc946ab4b077f8db96a408a2) | `f7101608ac80d170490f2b67e373925c7e38b36a` | `claude/amd64-r1-e1-gate` |
| Gate на legacy base | [`dac80b946d13be64b711ed9e537680a576e4c452`](https://github.com/ok-ucu/gnss-denied-uav-navigation/commit/dac80b946d13be64b711ed9e537680a576e4c452) | `c75eeaeec8d6a9307be50b3c60b25cf3e72b3b61` | `amd64-r1-e1-gate` |
| Author intake | [`f9e775dda0bee54c37e478ddc365838b2f0b414c`](https://github.com/ok-ucu/gnss-denied-uav-navigation/commit/f9e775dda0bee54c37e478ddc365838b2f0b414c) | `1655acc92a918405bea48acf86d1cb066bccc0eb` | `review/amd64-r1-e1-author-intake` |
| Початкове незалежне ревю | [`1784f219f4edd8aa8b48178936077a2b59e1ec0c`](https://github.com/ok-ucu/gnss-denied-uav-navigation/commit/1784f219f4edd8aa8b48178936077a2b59e1ec0c) | `fad5bcadeb18fcecb82851b31506a5bd292f5cdb` | `evidence/amd64-r1-e1-author-independent-review` |
| Проміжне ревю Finding 3 | [`e8bef0509c81e4b3c365363f946a65212cdab89a`](https://github.com/ok-ucu/gnss-denied-uav-navigation/commit/e8bef0509c81e4b3c365363f946a65212cdab89a) | `e3ebcfcd80faf80e485a543fe4534b37219a2c4e` | `evidence/amd64-r1-e1-final-independent-acceptance` |
| Прийнятий Е1 | [`fb952666de119f9c3a81f1ccecea5ac0a1b64ec0`](https://github.com/ok-ucu/gnss-denied-uav-navigation/commit/fb952666de119f9c3a81f1ccecea5ac0a1b64ec0) | `4f19dd66a6083b5ab02660823c993bb904a399b4` | `fix/amd64-r1-e1-review-corrections` |
| Фінальне приймання Е1 | [`b4d0a4ca0c91720bcac40afb378ed9771a1b82ee`](https://github.com/ok-ucu/gnss-denied-uav-navigation/commit/b4d0a4ca0c91720bcac40afb378ed9771a1b82ee) | `92688dee8078f580bfe778d2cd81f2e8512cf7e6` | `evidence/amd64-r1-e1-finding3-acceptance` |
| Closure evidence | [`fe9ce5334937602b51aa06ba7ea740702de4cf3f`](https://github.com/ok-ucu/gnss-denied-uav-navigation/commit/fe9ce5334937602b51aa06ba7ea740702de4cf3f) | `31fcddbbcc612b49f328618a8e5ca592da4ec27b` | `evidence/amd64-r1-e1-final-closure` |
| V9 source | [`4d12cbbdee58192d2fb886992c558ee764ca3cc1`](https://github.com/ok-ucu/gnss-denied-uav-navigation/commit/4d12cbbdee58192d2fb886992c558ee764ca3cc1) | `d879d5918d720abf2c5baf084b24f2770257c72e` | `review/legacy-v9-no-derotation-20261206` |
| V9 evidence | [`08ed82ed1d2b825c66fc4cd2df8a4b2bef9149f8`](https://github.com/ok-ucu/gnss-denied-uav-navigation/commit/08ed82ed1d2b825c66fc4cd2df8a4b2bef9149f8) | `2123bfc4b89db600fe0ae73e96cead3e147684dd` | `evidence/legacy-v9-runtime-pass-20261206` |
| Оцінка Е2 | [`da44c7335a21a11a854afb7220d9c5bf4e9cf2c4`](https://github.com/ok-ucu/gnss-denied-uav-navigation/commit/da44c7335a21a11a854afb7220d9c5bf4e9cf2c4) | `96d7f87652373559d71cfb4bd7187f0d71743b27` | `evidence/amd64-r1-e2-comprehensive-validation` |
| Валідатор Е2, zero span | [`1db1d87c8d127cb31ccf204fd0b83684e30d6575`](https://github.com/ok-ucu/gnss-denied-uav-navigation/commit/1db1d87c8d127cb31ccf204fd0b83684e30d6575) | `8c46a759939cd962a16460d4be325905754a641c` | `fix/amd64-r1-e2-offline-validator` |
| Валідатор Е2, phase markers | [`22ac0b198531a491c7eab1be7b8d0d3d50f5651c`](https://github.com/ok-ucu/gnss-denied-uav-navigation/commit/22ac0b198531a491c7eab1be7b8d0d3d50f5651c) | `3a1d4f1c2da795116fd20721930a1a58c12218cf` | `fix/amd64-r1-e2-offline-validator` |
| Е0 evidence | [`e2db5cdcdf6acd6becbe033721fb93bffcc761dc`](https://github.com/ok-ucu/gnss-denied-uav-navigation/commit/e2db5cdcdf6acd6becbe033721fb93bffcc761dc) | `d635467d780420a043d5eeabdd63baf3f779be7b` | `evidence/legacy-amd64-e0-20261206` |
| TIMESYNC | [`b410cdb8d62a9b330577ff3a407eb1cb9e316693`](https://github.com/ok-ucu/gnss-denied-uav-navigation/commit/b410cdb8d62a9b330577ff3a407eb1cb9e316693) | `04b3884c6ec3a0ef481dcd7c8c060418c3bf3884` | `evidence/legacy-mavros-timesync-pass-20261206` |
| EKF3 final | [`7d6f2d3c407c39d98dfe309f3213d25af4bf4331`](https://github.com/ok-ucu/gnss-denied-uav-navigation/commit/7d6f2d3c407c39d98dfe309f3213d25af4bf4331) | `bb49cbe646ec789d6f3c4d5d90ebfc0d08db3cf1` | `evidence/legacy-ekf3-final-validation-20261206` |
| Інтеграційна матриця | [`e0cde844d29d5e565f293a0cd1896278f778038b`](https://github.com/ok-ucu/gnss-denied-uav-navigation/commit/e0cde844d29d5e565f293a0cd1896278f778038b) | `d2a1682165c070e31beb09315f077b469aacceae` | `evidence/legacy-phase1-final-integration-20261206` |

SHA-256 машинного маніфесту `1ffdd7097c56c6b78f6a0d136ce44ef008bd8bca22dfd3e0217243c6565b1719`.
