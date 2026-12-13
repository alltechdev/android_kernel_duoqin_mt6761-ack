# SPDX-License-Identifier: GPL-2.0-only
obj-$(CONFIG_TOUCHSCREEN_QIN_F21_GSL3680) += f21-gsl3680.o
f21-gsl3680-y := f21-gsl.o gsl_point_id.o
f21-gsl3680-y += gesture/tracking.o gesture/direction.o gesture/recognition.o
f21-gsl3680-y += gesture/lifecycle.o gesture/joint.o
f21-gsl3680-y += tpd_debug.o
ccflags-y += -I$(src)
