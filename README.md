# Adreno740

Native XNU Adreno driver. Owns GMU startup, the CP ring, BOs, native 4 KiB SMMU contexts, fences and cache maintenance.

CPU pages may be 4 KiB or 16 KiB, as the kernel is built ([page tables](https://unixnu.com/porting/page-tables)); the GPU's SMMU tables, BO sizes, spans and GPU addresses stay 4 KiB in both. On a 16 KiB kernel every BO, pool cut, SMMU table page and the render server's mailbox takes whole CPU pages, so a page's cache attribute and a client's view of it are never shared; the spans and the GPU mapping still cover only the BO's own bytes. `tests/test_cpu_pages.cpp` covers both page sizes on the host.

Current state on sheng (Adreno 740): GPU commands and the scanout copy run on hardware. The same driver carries an Adreno 732 (SM7675, `gen71100` firmware) profile for uke; its SoC-specific values are selected from the GPU node's `qcom,chipid` and `reg-names`, but the uke path has not run on a device yet. The rootstockos `asteroids-a810` branch adds the Adreno 810 (SM7635, `gen80300` firmware) GMU and GPU-context path for the Nothing Phone (3a).

Build and interface details: [documentation](https://unixnu.com/drivers/adreno740). Component sources and dependencies: [catalog](https://unixnu.com/reference/components).
