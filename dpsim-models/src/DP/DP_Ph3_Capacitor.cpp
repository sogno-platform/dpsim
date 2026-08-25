/* Copyright 2017-2021 Institute for Automation of Complex Power Systems,
 *                     EONERC, RWTH Aachen University
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *********************************************************************************/

#include <dpsim-models/DP/DP_Ph3_Capacitor.h>

using namespace CPS;
using namespace CPS::DP::Ph3;

DP::Ph3::Capacitor::Capacitor(String uid, String name, Logger::Level logLevel)
    : MNASimPowerComp<Complex>(uid, name, true, true, logLevel),
      Base::Ph3::Capacitor(mAttributes) {
  mPhaseType = PhaseType::ABC;
  setTerminalNumber(2);
  mEquivCurrent = MatrixComp::Zero(3, 1);
  **mIntfVoltage = MatrixComp::Zero(3, 1);
  **mIntfCurrent = MatrixComp::Zero(3, 1);
}

SimPowerComp<Complex>::Ptr DP::Ph3::Capacitor::clone(String name) {
  auto copy = Capacitor::make(name, mLogLevel);
  copy->setParameters(**mCapacitance);
  return copy;
}

void DP::Ph3::Capacitor::initializeFromNodesAndTerminals(Real frequency) {

  Real omega = 2 * PI * frequency;
  MatrixComp susceptance = Matrix::Zero(3, 3);

  susceptance << Complex(0, omega * (**mCapacitance)(0, 0)),
      Complex(0, omega * (**mCapacitance)(0, 1)),
      Complex(0, omega * (**mCapacitance)(0, 2)),
      Complex(0, omega * (**mCapacitance)(1, 0)),
      Complex(0, omega * (**mCapacitance)(1, 1)),
      Complex(0, omega * (**mCapacitance)(1, 2)),
      Complex(0, omega * (**mCapacitance)(2, 0)),
      Complex(0, omega * (**mCapacitance)(2, 1)),
      Complex(0, omega * (**mCapacitance)(2, 2));

  // ---------------------------------------------------------------------------
  // IMPORTANT DP / PF CONVENTION CONVERSION
  // ---------------------------------------------------------------------------
  // Power-flow node voltages are line-line RMS phasors.
  // DP::Ph3 electrical states use phase-peak complex envelopes.
  //
  // This conversion is already used by DP::Ph3::PiLine, DP::Ph3::Inductor and
  // DP::Ph3::Resistor and must also be used by the primitive capacitor. The
  // previous implementation omitted the RMS3PH_TO_PEAK1PH factor here, which
  // initialized the capacitor state too small by sqrt(3/2) and produced a
  // startup transient after PF initialization.
  // ---------------------------------------------------------------------------

  MatrixComp vInitABC = MatrixComp::Zero(3, 1);

  vInitABC(0, 0) =
      RMS3PH_TO_PEAK1PH * (initialSingleVoltage(1) - initialSingleVoltage(0));

  vInitABC(1, 0) = vInitABC(0, 0) * SHIFT_TO_PHASE_B;

  vInitABC(2, 0) = vInitABC(0, 0) * SHIFT_TO_PHASE_C;

  **mIntfVoltage = vInitABC;

  **mIntfCurrent = susceptance * **mIntfVoltage;

  SPDLOG_LOGGER_INFO(mSLog, "\n--- Initialize from power flow ---");
}

void DP::Ph3::Capacitor::initVars(Real omega, Real timeStep) {
  mOmega = omega;

  Matrix a = timeStep / 2 * (**mCapacitance).inverse();
  Real b = timeStep * omega / 2.;

  Matrix equivCondReal = a.inverse();
  Matrix equivCondImag = b * equivCondReal;
  mEquivCond = Matrix::Zero(3, 3);
  mEquivCond << Complex(equivCondReal(0, 0), equivCondImag(0, 0)),
      Complex(equivCondReal(0, 1), equivCondImag(0, 1)),
      Complex(equivCondReal(0, 2), equivCondImag(0, 2)),
      Complex(equivCondReal(1, 0), equivCondImag(1, 0)),
      Complex(equivCondReal(1, 1), equivCondImag(1, 1)),
      Complex(equivCondReal(1, 2), equivCondImag(1, 2)),
      Complex(equivCondReal(2, 0), equivCondImag(2, 0)),
      Complex(equivCondReal(2, 1), equivCondImag(2, 1)),
      Complex(equivCondReal(2, 2), equivCondImag(2, 2));

  Matrix mPrevVoltCoeffReal = equivCondReal;
  Matrix mPrevVoltCoeffImag = -b * equivCondReal;

  mPrevVoltCoeff = Matrix::Zero(3, 3);
  mPrevVoltCoeff << Complex(mPrevVoltCoeffReal(0, 0), mPrevVoltCoeffImag(0, 0)),
      Complex(mPrevVoltCoeffReal(0, 1), mPrevVoltCoeffImag(0, 1)),
      Complex(mPrevVoltCoeffReal(0, 2), mPrevVoltCoeffImag(0, 2)),
      Complex(mPrevVoltCoeffReal(1, 0), mPrevVoltCoeffImag(1, 0)),
      Complex(mPrevVoltCoeffReal(1, 1), mPrevVoltCoeffImag(1, 1)),
      Complex(mPrevVoltCoeffReal(1, 2), mPrevVoltCoeffImag(1, 2)),
      Complex(mPrevVoltCoeffReal(2, 0), mPrevVoltCoeffImag(2, 0)),
      Complex(mPrevVoltCoeffReal(2, 1), mPrevVoltCoeffImag(2, 1)),
      Complex(mPrevVoltCoeffReal(2, 2), mPrevVoltCoeffImag(2, 2));

  mEquivCurrent = -mPrevVoltCoeff * **mIntfVoltage - **mIntfCurrent;
}

void DP::Ph3::Capacitor::mnaCompInitialize(Real omega, Real timeStep,
                                           Attribute<Matrix>::Ptr leftVector) {
  updateMatrixNodeIndices();
  initVars(omega, timeStep);
}

void DP::Ph3::Capacitor::mnaCompApplySystemMatrixStamp(
    SparseMatrixRow &systemMatrix) {
  MNAStampUtils::stampAdmittanceMatrix(
      mEquivCond, systemMatrix, matrixNodeIndex(0), matrixNodeIndex(1),
      terminalNotGrounded(0), terminalNotGrounded(1), mSLog);
}

void DP::Ph3::Capacitor::mnaCompApplyRightSideVectorStamp(
    RhsVector &rightVector) {
  mEquivCurrent = -**mIntfCurrent + -mPrevVoltCoeff * **mIntfVoltage;

  if (terminalNotGrounded(0)) {
    Math::setVectorElement(rightVector, matrixNodeIndex(0, 0),
                           mEquivCurrent(0, 0));
    Math::setVectorElement(rightVector, matrixNodeIndex(0, 1),
                           mEquivCurrent(1, 0));
    Math::setVectorElement(rightVector, matrixNodeIndex(0, 2),
                           mEquivCurrent(2, 0));
  }
  if (terminalNotGrounded(1)) {
    Math::setVectorElement(rightVector, matrixNodeIndex(1, 0),
                           -mEquivCurrent(0, 0));
    Math::setVectorElement(rightVector, matrixNodeIndex(1, 1),
                           -mEquivCurrent(1, 0));
    Math::setVectorElement(rightVector, matrixNodeIndex(1, 2),
                           -mEquivCurrent(2, 0));
  }
}

void DP::Ph3::Capacitor::mnaAddCompactRightSideVectorStamp(
    Matrix &rightVector) {
  const MatrixComp &history = mEquivCurrent;
  if (terminalNotGrounded(0))
    for (UInt phase = 0; phase < 3; ++phase)
      Math::addToVectorElement(rightVector, matrixNodeIndex(0, phase),
                               history(phase, 0));
  if (terminalNotGrounded(1))
    for (UInt phase = 0; phase < 3; ++phase)
      Math::addToVectorElement(rightVector, matrixNodeIndex(1, phase),
                               -history(phase, 0));
}

void DP::Ph3::Capacitor::mnaCompAddPreStepDependencies(
    AttributeBase::List &prevStepDependencies,
    AttributeBase::List &attributeDependencies,
    AttributeBase::List &modifiedAttributes) {
  // actually depends on C, but then we'd have to modify the system matrix anyway
  modifiedAttributes.push_back(mRightVector);
  prevStepDependencies.push_back(mIntfCurrent);
  prevStepDependencies.push_back(mIntfVoltage);
}

void DP::Ph3::Capacitor::mnaCompPreStep(Real time, Int timeStepCount) {
  mnaCompApplyRightSideVectorStamp(**mRightVector);
}

void DP::Ph3::Capacitor::mnaCompAddPostStepDependencies(
    AttributeBase::List &prevStepDependencies,
    AttributeBase::List &attributeDependencies,
    AttributeBase::List &modifiedAttributes,
    Attribute<Matrix>::Ptr &leftVector) {
  attributeDependencies.push_back(leftVector);
  modifiedAttributes.push_back(mIntfVoltage);
  modifiedAttributes.push_back(mIntfCurrent);
}

void DP::Ph3::Capacitor::mnaCompPostStep(Real time, Int timeStepCount,
                                         Attribute<Matrix>::Ptr &leftVector) {
  mnaCompUpdateVoltage(**leftVector);
  mnaCompUpdateCurrent(**leftVector);
}

void DP::Ph3::Capacitor::mnaCompUpdateVoltage(const Matrix &leftVector) {
  // v1 - v0
  const bool terminal0Connected = terminalNotGrounded(0);
  const bool terminal1Connected = terminalNotGrounded(1);
  const Matrix::Index imaginaryOffset = leftVector.rows() / 2;
  for (UInt phase = 0; phase < 3; ++phase) {
    Complex voltage(0., 0.);
    if (terminal1Connected) {
      const Matrix::Index row = matrixNodeIndex(1, phase);
      voltage =
          Complex(leftVector(row, 0), leftVector(row + imaginaryOffset, 0));
    }
    if (terminal0Connected) {
      const Matrix::Index row = matrixNodeIndex(0, phase);
      voltage -=
          Complex(leftVector(row, 0), leftVector(row + imaginaryOffset, 0));
    }
    (**mIntfVoltage)(phase, 0) = voltage;
  }
}

void DP::Ph3::Capacitor::mnaCompUpdateCurrent(const Matrix &leftVector) {
  // Fuse the fixed-size matrix-vector product with the history term.
  const MatrixComp &voltage = **mIntfVoltage;
  MatrixComp &current = **mIntfCurrent;
  for (Int phase = 0; phase < 3; ++phase)
    current(phase, 0) = mEquivCond(phase, 0) * voltage(0, 0) +
                        mEquivCond(phase, 1) * voltage(1, 0) +
                        mEquivCond(phase, 2) * voltage(2, 0) +
                        mEquivCurrent(phase, 0);
}
