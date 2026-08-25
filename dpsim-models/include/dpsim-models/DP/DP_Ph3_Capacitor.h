/* Copyright 2017-2021 Institute for Automation of Complex Power Systems,
 *                     EONERC, RWTH Aachen University
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *********************************************************************************/

#pragma once

#include <dpsim-models/Base/Base_Ph3_Capacitor.h>
#include <dpsim-models/MNASimPowerComp.h>
#include <dpsim-models/Solver/MNAInterface.h>

namespace CPS {
namespace DP {
namespace Ph3 {
/// \brief Capacitor model
///
/// The capacitor is represented by a DC equivalent circuit which
/// corresponds to one iteration of the trapezoidal integration method.
/// The equivalent DC circuit is a resistance in parallel with a current source.
/// The resistance is constant for a defined time step and system
/// frequency and the current source changes for each iteration.
class Capacitor : public MNASimPowerComp<Complex>,
                  public Base::Ph3::Capacitor,
                  public SharedFactory<Capacitor> {
protected:
  /// DC equivalent current source [A]
  MatrixComp mEquivCurrent = Matrix::Zero(3, 1);
  /// Equivalent conductance [S]
  MatrixComp mEquivCond = Matrix::Zero(3, 1);
  /// Coefficient in front of previous voltage value
  MatrixComp mPrevVoltCoeff;
  /// init resistive companion model of capacitor
  void initVars(Real omega, Real timeStep);
  /// Reference frequency initVars() was last called with
  Real mOmega = 0.0;

public:
  /// Defines UID, name and logging level
  Capacitor(String uid, String name,
            Logger::Level logLevel = Logger::Level::off);
  /// Defines name, component parameters and logging level
  Capacitor(String name, Logger::Level logLevel = Logger::Level::off)
      : Capacitor(name, name, logLevel) {}

  SimPowerComp<Complex>::Ptr clone(String name) override;

  // #### General ####
  /// Initializes component from power flow data
  void initializeFromNodesAndTerminals(Real frequency) override;
  // #### MNA section ####
  /// Initializes internal variables of the component
  bool mnaUpdateTimeStep(Real timeStep) override {
    if (timeStep <= 0)
      return false;

    initVars(mOmega, timeStep);
    return true;
  }
  void mnaCompInitialize(Real omega, Real timeStep,
                         Attribute<Matrix>::Ptr leftVector) override;
  /// Stamps system matrix
  void mnaCompApplySystemMatrixStamp(SparseMatrixRow &systemMatrix) override;
  /// Stamps right side (source) vector
  void mnaCompApplyRightSideVectorStamp(RhsVector &rightVector) override;
  Bool mnaHasCompactRightSideVectorStamp() const override { return true; }
  void mnaAddCompactRightSideVectorStamp(Matrix &rightVector) override;
  /// Update interface voltage from MNA system result
  void mnaCompUpdateVoltage(const Matrix &leftVector) override;
  /// Update interface current from MNA system result
  void mnaCompUpdateCurrent(const Matrix &leftVector) override;

  void mnaCompPreStep(Real time, Int timeStepCount) override;
  void mnaCompPostStep(Real time, Int timeStepCount,
                       Attribute<Matrix>::Ptr &leftVector) override;

  /// Add MNA pre step dependencies
  void mnaCompAddPreStepDependencies(
      AttributeBase::List &prevStepDependencies,
      AttributeBase::List &attributeDependencies,
      AttributeBase::List &modifiedAttributes) override;

  /// Add MNA post step dependencies
  void
  mnaCompAddPostStepDependencies(AttributeBase::List &prevStepDependencies,
                                 AttributeBase::List &attributeDependencies,
                                 AttributeBase::List &modifiedAttributes,
                                 Attribute<Matrix>::Ptr &leftVector) override;
};
} // namespace Ph3
} // namespace DP
} // namespace CPS
