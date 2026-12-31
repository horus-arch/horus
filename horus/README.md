# horus

The metapackage of HORUS: it has no code, and depends on every package of the core. Building it builds everything but the
tests of the whole system:

```bash
colcon build --packages-up-to horus
```
