############################################################################
#
#   Copyright (c) 2026 FSR, TU Darmstadt. All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
# 1. Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright
#    notice, this list of conditions and the following disclaimer in
#    the documentation and/or other materials provided with the
#    distribution.
# 3. Neither the name PX4 nor the names of its contributors may be
#    used to endorse or promote products derived from this software
#    without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
# OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
# AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
############################################################################


# Fault models for flight-test fault injection, ported from the ADP Gazebo fault plugins.
px4_add_library(fault_injection_lib
	BatteryLeakModel.cpp
	GpsFaultModel.cpp
	MotorFaultChain.cpp
	SafetyMonitor.cpp
)

# Hooks used by the mixer, gyro drivers, GPS selection and battery library
# (subscribe to fault_injection_state, read parameters / calibration).
px4_add_library(fault_injection_hooks
	BatteryLeakHook.cpp
	GpsFaultHook.cpp
	GyroFaultHook.cpp
	MotorFaultHook.cpp
)
target_link_libraries(fault_injection_hooks PUBLIC fault_injection_lib sensor_calibration)

px4_add_unit_gtest(SRC MotorFaultModelTest.cpp LINKLIBS fault_injection_lib)
px4_add_unit_gtest(SRC MotorFaultChainTest.cpp LINKLIBS fault_injection_lib)
# chain compiled with every fault switched off (includes MotorFaultChain.cpp itself)
px4_add_unit_gtest(SRC MotorFaultChainDisabledTest.cpp)
px4_add_unit_gtest(SRC GyroFaultModelTest.cpp LINKLIBS fault_injection_lib)
px4_add_unit_gtest(SRC GpsFaultModelTest.cpp LINKLIBS fault_injection_lib)
px4_add_unit_gtest(SRC BatteryLeakModelTest.cpp LINKLIBS fault_injection_lib)
px4_add_unit_gtest(SRC SafetyMonitorTest.cpp LINKLIBS fault_injection_lib)
