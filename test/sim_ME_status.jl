#
# Copyright (c) 2021 Tobias Thummerer, Lars Mikelsons, Josef Kircher
# Licensed under the MIT license. See LICENSE file in the project root for details.
#

# Handling of the status `fmiXDiscard` and `fmiXError` while solving ME-FMUs:
# - discard: The step is repeated with a smaller step size (FMISpec2.0.4[p.19], FMISpec3.0 (2.2.4)).
# - error: The simulation is terminated, the solution is marked with `success=false`.

using FMIImport.FMICore: fmi2StatusOK, fmi2StatusDiscard, fmi2StatusError

fmuStruct, fmu = getFMUStruct("SpringPendulum1D", :ME)

# the tests assert on errors by default, here the status must be handled by the solver
executionConfig = fmu.executionConfig
fmu.executionConfig = deepcopy(executionConfig)
fmu.executionConfig.assertOnError = false
fmu.executionConfig.assertOnDiscard = false

# Replacement for `fmi2GetDerivatives` / `fmi3GetContinuousStateDerivatives` (identical signature and
# status values), that returns `STATUS_VALUE` for the calls `STATUS_CALLS[]` ∈ `STATUS_RANGE`.
STATUS_CALLS = Ref(0)
STATUS_RANGE = Ref(0:-1)
STATUS_VALUE = Ref(fmi2StatusOK)
STATUS_ORIGINAL = Ref(C_NULL)
function statusGetDerivatives(_c::Ptr{Cvoid}, derivatives::Ptr{Cdouble}, nx::Csize_t)
    STATUS_CALLS[] += 1
    if STATUS_CALLS[] ∈ STATUS_RANGE[]
        return STATUS_VALUE[]
    end
    return ccall(
        STATUS_ORIGINAL[],
        typeof(fmi2StatusOK),
        (Ptr{Cvoid}, Ptr{Cdouble}, Csize_t),
        _c,
        derivatives,
        nx,
    )
end

fieldGetDerivatives =
    isa(fmu, FMU2) ? :cGetDerivatives : :cGetContinuousStateDerivatives
STATUS_ORIGINAL[] = getfield(fmu, fieldGetDerivatives)
setfield!(
    fmu,
    fieldGetDerivatives,
    @cfunction(
        statusGetDerivatives,
        typeof(fmi2StatusOK),
        (Ptr{Cvoid}, Ptr{Cdouble}, Csize_t)
    )
)

simulate = function (range, status)
    STATUS_CALLS[] = 0
    STATUS_RANGE[] = range
    STATUS_VALUE[] = status
    return simulateME(fmuStruct; tspan = (0.0, 1.0), solver = Tsit5())
end

# reference
solution = simulate(0:-1, fmi2StatusOK)
@test solution.success
x_ref = solution.states.u[end]

# discard: step is repeated with a smaller step size, the simulation continues
solution = simulate(20:22, fmi2StatusDiscard)
@test STATUS_CALLS[] > 22
@test solution.success
@test solution.states.t[end] == 1.0
@test isapprox(solution.states.u[end], x_ref; atol = 1e-2)

# permanent discard: no step size is accepted, the solver gives up
solution = simulate(20:typemax(Int), fmi2StatusDiscard)
@test !solution.success
@test solution.states.t[end] < 1.0

# error: the simulation is terminated
solution = simulate(20:typemax(Int), fmi2StatusError)
@test !solution.success
@test solution.states.t[end] < 1.0

# the FMU is usable again after the failed simulations
solution = simulate(0:-1, fmi2StatusOK)
@test solution.success
@test isapprox(solution.states.u[end], x_ref; atol = 1e-6)

# cleanup
setfield!(fmu, fieldGetDerivatives, STATUS_ORIGINAL[])
fmu.executionConfig = executionConfig
unloadFMU(fmu)
