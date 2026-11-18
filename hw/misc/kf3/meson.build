# SPDX-License-Identifier: Apache-2.0 OR GPL-2.0-or-later
# kf3-gpu（kayfabe）：ホストの NVIDIA の GPU を、ホストが使ったままゲストに見せる装置。C の部分は kayfabe の
# qemu/hw/misc/kf3 の写しで、本体は kayfabe の crates/kf-qemu を組んだ libkf_qemu.a。archive の道は選択肢
# kf3_archive（configure の --kf3-archive）で渡し、空なら装置を組まない。
kf3_archive = get_option('kf3_archive')
if kf3_archive != ''
  kf3_dep = declare_dependency(
    link_args: ['-Wl,--start-group', kf3_archive, '-Wl,--end-group', '-lpthread', '-ldl', '-lm'],
  )
  system_ss.add(when: 'CONFIG_KF3', if_true: [files('kf3.c'), kf3_dep])
endif
