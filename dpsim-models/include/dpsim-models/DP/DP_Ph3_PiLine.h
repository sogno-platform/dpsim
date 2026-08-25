/* Author: Christoph Wirtz <christoph.wirtz@fgh-ma.de>
 * SPDX-FileCopyrightText: 2025 FGH e.V.
 * SPDX-License-Identifier: MPL-2.0
 */

#pragma once

#include <dpsim-models/Base/Base_Ph3_PiLine.h>
#include <dpsim-models/CompositePowerComp.h>
#include <dpsim-models/DP/DP_Ph3_Capacitor.h>
#include <dpsim-models/DP/DP_Ph3_Inductor.h>
#include <dpsim-models/DP/DP_Ph3_Resistor.h>
#include <dpsim-models/Solver/MNATearInterface.h>

namespace CPS {
namespace DP {
namespace Ph3 {
/// \brief PI-line dynamic phasor model
///
/// This model consists sub components to represent the
/// RLC elements of a PI-line.
class PiLine : public CompositePowerComp<Complex>,
               public MNATearInterface,
               public Base::Ph3::PiLine,
               public SharedFactory<PiLine> {
protected:
  Bool mUseSubcomponents = true;
  MatrixComp mDirectSeriesCond = MatrixComp::Zero(3, 3);
  MatrixComp mDirectInductorAdmittance = MatrixComp::Zero(3, 3);
  MatrixComp mDirectSeriesSystemInverse = MatrixComp::Identity(3, 3);
  MatrixComp mDirectSeriesCurrent = MatrixComp::Zero(3, 1);
  MatrixComp mDirectSeriesVoltage = MatrixComp::Zero(3, 1);
  MatrixComp mDirectSeriesHistory = MatrixComp::Zero(3, 1);
  Complex mDirectSeriesPrevCurrentFactor = 0.;
  MatrixComp mDirectCapCond = MatrixComp::Zero(3, 3);
  MatrixComp mDirectCapPrevVoltCoeff = MatrixComp::Zero(3, 3);
  MatrixComp mDirectCapCurrent0 = MatrixComp::Zero(3, 1);
  MatrixComp mDirectCapCurrent1 = MatrixComp::Zero(3, 1);
  MatrixComp mDirectCapVoltage0 = MatrixComp::Zero(3, 1);
  MatrixComp mDirectCapVoltage1 = MatrixComp::Zero(3, 1);
  MatrixComp mDirectCapHistory0 = MatrixComp::Zero(3, 1);
  MatrixComp mDirectCapHistory1 = MatrixComp::Zero(3, 1);
  /// True after createSubComponents() runs; prevents double-construction.
  /// Series Inductance submodel
  std::shared_ptr<Inductor> mSubSeriesInductor;
  /// Series Resistor submodel
  std::shared_ptr<Resistor> mSubSeriesResistor;
  /// Parallel Resistor submodel at Terminal 0
  std::shared_ptr<Resistor> mSubParallelResistor0;
  // Parallel Capacitor submodel at Terminal 0
  std::shared_ptr<Capacitor> mSubParallelCapacitor0;
  /// Parallel resistor submodel at Terminal 1
  std::shared_ptr<Resistor> mSubParallelResistor1;
  /// Parallel capacitor submodel at Terminal 1
  std::shared_ptr<Capacitor> mSubParallelCapacitor1;
  /// Right side vectors of subcomponents
  std::vector<const RhsVector *> mRightVectorStamps;

public:
  /// Defines UID, name and logging level
  PiLine(String uid, String name, Logger::Level logLevel = Logger::Level::off);
  PiLine(String uid, String name, Bool useSubcomponents,
         Logger::Level logLevel = Logger::Level::off);
  /// Defines name and logging level
  PiLine(String name, Logger::Level logLevel = Logger::Level::off)
      : PiLine(name, name, logLevel) {}
  PiLine(String name, Bool useSubcomponents,
         Logger::Level logLevel = Logger::Level::off)
      : PiLine(name, name, useSubcomponents, logLevel) {}

  SimPowerComp<Complex>::Ptr clone(String copySuffix) override;

  // #### General ####
  /// Constructs and registers MNA subcomponents; idempotent.
  void createSubComponents() override;
  /// Derives values from power flow data and pushes them to subcomponents
  void initializeParentFromNodesAndTerminals(Real frequency) override;
  void mnaParentInitialize(Real omega, Real timeStep,
                           Attribute<Matrix>::Ptr leftVector) override;
  void mnaParentApplySystemMatrixStamp(SparseMatrixRow &systemMatrix) override;
  void mnaParentApplyRightSideVectorStamp(RhsVector &rightVector) override;

  // #### MNA section ####
  /// Updates internal current variable of the component
  void mnaCompUpdateCurrent(const Matrix &leftVector) override;
  /// Updates internal voltage variable of the component
  void mnaCompUpdateVoltage(const Matrix &leftVector) override;
  /// MNA pre and post step operations
  /// Holds nothing derived from the timestep.
  bool mnaParentUpdateTimeStep(Real timeStep) override { return true; }
  void mnaParentPreStep(Real time, Int timeStepCount) override;
  void mnaParentPostStep(Real time, Int timeStepCount,
                         Attribute<Matrix>::Ptr &leftVector) override;
  /// add MNA pre and post step dependencies
  void mnaParentAddPreStepDependencies(
      AttributeBase::List &prevStepDependencies,
      AttributeBase::List &attributeDependencies,
      AttributeBase::List &modifiedAttributes) override;
  void
  mnaParentAddPostStepDependencies(AttributeBase::List &prevStepDependencies,
                                   AttributeBase::List &attributeDependencies,
                                   AttributeBase::List &modifiedAttributes,
                                   Attribute<Matrix>::Ptr &leftVector) override;

  MNAInterface::List mnaTearGroundComponents() override;
  void mnaTearInitialize(Real omega, Real timeStep) override;
  void mnaTearApplyMatrixStamp(SparseMatrixRow &tearMatrix) override;
  void mnaTearApplyVoltageStamp(Matrix &voltageVector) override;
  void mnaTearPostStep(MatrixComp voltage, MatrixComp current) override;
};
} // namespace Ph3
} // namespace DP
} // namespace CPS
