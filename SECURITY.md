# Security

Please report a security problem privately, with the **Report a vulnerability** button on this
repository's **Security** tab, rather than in a public issue.

Pomegranate reads files it cannot trust: disc images (`.chd`, `.iso`, `.bin`/`.cue`) and the
programs and IRX modules on them, PS2 ELF files, memory card images, save states, input scripts,
and its settings file. A crash, hang or memory error that a crafted file can cause is worth
reporting.
