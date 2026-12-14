# Changelog

All notable changes to this project will be documented in this file.
The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and this project adheres to [Semantic Versioning](https://semver.org/).

## [1.5.0](https://github.com/sogno-platform/dpsim/compare/v1.4.0...v1.5.0) (2026-12-14)


### Added

* **cim:** read the transformer magnetizing branch from PowerTransformerEnd ([bb73a4e](https://github.com/sogno-platform/dpsim/commit/bb73a4e3cb9c9f3b9a695e7875dc38d9f1e5e699))
* **examples:** add DP Ph3 inverter modal comparison ([f1065f4](https://github.com/sogno-platform/dpsim/commit/f1065f4fff0130840575b989f5cc05cbd94d5375))
* **models:** add EMT Ph3 PQLoad ([e088744](https://github.com/sogno-platform/dpsim/commit/e0887442bed1dd9831e17585b87a18bdfcb843ed))
* **models:** add switch modes to EMT and DP switches ([efde609](https://github.com/sogno-platform/dpsim/commit/efde609f2de09f51a85da627df5b8c5a406817f3))
* **models:** add switching modes to DP::Ph1::Switch ([a5c983a](https://github.com/sogno-platform/dpsim/commit/a5c983a64f4097851aecd0c8b36d0b53f4f3485d))
* **models:** add the EMT::Ph3 half decoupling line and its test example ([b9dce6c](https://github.com/sogno-platform/dpsim/commit/b9dce6cafd99ac9be0d271bce4ed2696bfcadc9e))
* **models:** add the SP::Ph3 and DP::Ph3 transformer models ([78a924c](https://github.com/sogno-platform/dpsim/commit/78a924c803b8fd92aad424baebab7a242941bb9b))
* **models:** give the EMT_Ph3 half decoupling line its travel-time delay ([0789116](https://github.com/sogno-platform/dpsim/commit/07891162af8d26f2bd7e6da06c0fb16a9116664f))
* **models:** give the EMT::Ph3 transformer a magnetizing branch instead of snubbers ([909a87f](https://github.com/sogno-platform/dpsim/commit/909a87f49f07a2dacdaf7157e83362d87b9a6950))
* **models:** give the Ph1 transformers a magnetizing branch instead of snubbers ([1054df7](https://github.com/sogno-platform/dpsim/commit/1054df781337a1de436dd98a0eaa0240ee574db8))
* **models:** implement the half decoupling line initialisation and step ([f8c5cb7](https://github.com/sogno-platform/dpsim/commit/f8c5cb79d39c3d89448bbd815b0e431237fe7b8d))
* **models:** let the transformer reference winding be chosen explicitly ([a3b15bd](https://github.com/sogno-platform/dpsim/commit/a3b15bd2e7e71bfbe8a2a460cbd9ad5468b7ec6c))
* **models:** ramp the resistance on closing in exponential ZCS mode ([e7b59bf](https://github.com/sogno-platform/dpsim/commit/e7b59bf0df4206ba1fa8740dd21998e0dd05b75c))
* **models:** timestep change in DP containers and switches - 4th step of variable dt ([51d2239](https://github.com/sogno-platform/dpsim/commit/51d22391ea88b903912d81da04d0da1725cbb346))
* **models:** timestep change in DP passive elements - 2nd step of variable dt ([aca75a5](https://github.com/sogno-platform/dpsim/commit/aca75a535d0f9d7f714d978be0058e26e04992e8))
* **models:** timestep change in the DP ideal sources - 3rd step of variable dt ([72d3261](https://github.com/sogno-platform/dpsim/commit/72d3261131d474efac1b00944c056a38675d45ac))
* **models:** timestep change in the DP machines - 8th step of variable dt ([d516e33](https://github.com/sogno-platform/dpsim/commit/d516e3309cb1b6ccb13c33c44cdb64d0a9e49d88))
* **models:** timestep change in the DP Ph3 elements - 6th step of variable dt ([6081f51](https://github.com/sogno-platform/dpsim/commit/6081f512a7543f5d7aae166fcdb3c4b8f06331fb))
* **models:** timestep change in the remaining DP passive parts - 7th step of variable dt ([58e0954](https://github.com/sogno-platform/dpsim/commit/58e0954b9e8c40a42f7494e4a446766c5f7968f7))
* **pybind:** expose the EMT::Ph3 half decoupling line to Python ([337b36d](https://github.com/sogno-platform/dpsim/commit/337b36d7d12299693c305fdbf0113e239311a359))
* **pybind:** expose the steady-state initialization limits ([40d7051](https://github.com/sogno-platform/dpsim/commit/40d7051d2197ded824506b66cbe3668ee2f9ea11))
* **pybind:** expose the transformer magnetizing branch and the new Ph3 models ([f7b4167](https://github.com/sogno-platform/dpsim/commit/f7b4167e6a6f98ce62e3396e78c1e5729495490b))
* **solver:** expose and document the variable timestep - 9th step of variable dt ([1850a61](https://github.com/sogno-platform/dpsim/commit/1850a6136bb33cbc31d26243c07268b21b3c16de))
* **solver:** refine the timestep around scheduled events - 5th step of variable dt ([e488e18](https://github.com/sogno-platform/dpsim/commit/e488e1851729bb96ce3ef987a794c45d9f079c26))
* **solver:** timestep can change mid-run - 1st step of variable dt ([e780732](https://github.com/sogno-platform/dpsim/commit/e78073227776767e1546aeb09baec9a60dd0fc52))
* **statespace:** support DP Ph3 state-space extraction ([b8ecb8a](https://github.com/sogno-platform/dpsim/commit/b8ecb8af76e4e808571636a500bdddc69d6689e0))
* **statespace:** support split SSN contributors ([58a2253](https://github.com/sogno-platform/dpsim/commit/58a2253329f7fb82061bc9074cba172d42df5f29))


### Changed

* add native macOS support ([a82aa08](https://github.com/sogno-platform/dpsim/commit/a82aa0853907263d4de342fe40866559479dbdc6))
* apply clang-format to the std::cout removal ([9a14551](https://github.com/sogno-platform/dpsim/commit/9a14551891a4d8a128e685e9288c2911d93087d8))
* check the switch-count rejection precisely and cover EMT ([1c60a2c](https://github.com/sogno-platform/dpsim/commit/1c60a2cf8d0f73a9c67f94478e742c9b25ef3951))
* **conventions:** document DP Ph3 peak-envelope scaling ([ff2529e](https://github.com/sogno-platform/dpsim/commit/ff2529e1e1cbf75e3a7b67bed0a320a571120be7))
* cover more than 64 switches under system matrix recomputation ([3b1aa7a](https://github.com/sogno-platform/dpsim/commit/3b1aa7a70b84b611c73327b67ba04abd03a28404))
* **deps-dev:** bump browserslist from 4.21.4 to 4.28.8 in /docs/hugo ([e462da2](https://github.com/sogno-platform/dpsim/commit/e462da21f211735ba0d35aec0134b743db57ce1d))
* **deps:** bump pypa/gh-action-pypi-publish in /.github/workflows ([dedc3b6](https://github.com/sogno-platform/dpsim/commit/dedc3b6fbf08912ab8db3e516cf4fe988cfebdd6))
* **deps:** bump source-map-js from 1.2.1 to 1.2.4 in /docs/hugo ([6a9ae3f](https://github.com/sogno-platform/dpsim/commit/6a9ae3f94f10d07b31689fe5c516e1658669fc21))
* **examples:** add the transformer nameplate and open-secondary step sweep tests ([da272bd](https://github.com/sogno-platform/dpsim/commit/da272bdd1c6688eb80775365b238b8f048d511e3))
* **examples:** re-derive the hand-built transformer reference as a T-equivalent ([89f456a](https://github.com/sogno-platform/dpsim/commit/89f456aa333bbdb828be6efb58874b147fda6150))
* **examples:** update the half decoupling line test example ([e8ac690](https://github.com/sogno-platform/dpsim/commit/e8ac690810db12f81ed522ec57d2950da5cb661e))
* **macos:** fix villas default, drop hardcoded cmake options, revert graphviz leaks, move script to scripts/ ([e36c630](https://github.com/sogno-platform/dpsim/commit/e36c6308b9e0d5b4512cbbeaeebf067307a5dca7))
* **mna:** add RhsVector type for component right-side vectors ([d854399](https://github.com/sogno-platform/dpsim/commit/d854399e0246795e14f4b3c664e8930009715f8e)), closes [#729](https://github.com/sogno-platform/dpsim/issues/729)
* **mna:** store component right-side vectors as sparse vectors ([4734a0e](https://github.com/sogno-platform/dpsim/commit/4734a0eb21ea2b8ba052d350852c8855d903edc7)), closes [#729](https://github.com/sogno-platform/dpsim/issues/729)
* **models:** add SPDX headers and CODEOWNERS entries for the half decoupling line ([95b9023](https://github.com/sogno-platform/dpsim/commit/95b90235f38ac3cb31f6d9c4304644ef222dcc40))
* **models:** clarify switch model description ([567fce8](https://github.com/sogno-platform/dpsim/commit/567fce83676466fb7480bb0ff877d32cdddf0928))
* **models:** document the EMT::Ph3 half decoupling line ([6628ac1](https://github.com/sogno-platform/dpsim/commit/6628ac1e0c31b9ee2b2891fc61cc2dca3255cec6))
* **models:** document the transformer T-equivalent and the domain scaling conventions ([9250135](https://github.com/sogno-platform/dpsim/commit/925013514df6fcf979821d4148d6593262121e7f))
* **models:** drop the transformer snubber constants ([b7ff2b0](https://github.com/sogno-platform/dpsim/commit/b7ff2b04bb42991bfa7a7fd320dfc2330ea7cb40))
* **models:** extract common split SSN component logic ([096d19e](https://github.com/sogno-platform/dpsim/commit/096d19e89da94fcb70a0b4dbfaf14f44876c7ad9))
* **models:** name the windings in the transformer nominal voltage getters ([584df01](https://github.com/sogno-platform/dpsim/commit/584df01a19ed1f2f89554d1aaef0092c0da9fe1c))
* **models:** rename transformer nominal voltage End1/End2 to Primary/Secondary ([102ed11](https://github.com/sogno-platform/dpsim/commit/102ed11b36d438d030a647b0d3cbd8b8ec6dc7bc))
* **models:** resolve DP transformer winding orientation without swapping terminals ([f7f431a](https://github.com/sogno-platform/dpsim/commit/f7f431aaaaf9932f61db9a5c9528348285127cf9))
* **models:** resolve SP and EMT transformer winding orientation without swapping terminals ([32f82d8](https://github.com/sogno-platform/dpsim/commit/32f82d8cd336c511bd6fe3a68a1d8fec95c85b28))
* **notebooks:** build the transformer reference circuits as T-equivalents ([6911b90](https://github.com/sogno-platform/dpsim/commit/6911b902e0f47adce3ce8bf46464dea4901e5e89))
* **notebooks:** compare the WSCC9 steady-state drift by magnitude ([edaa825](https://github.com/sogno-platform/dpsim/commit/edaa825122bcde3ee38663fbf18210f1054afa4d))
* **notebooks:** compare the WSCC9 transient-stability drift by relative angle ([89d6838](https://github.com/sogno-platform/dpsim/commit/89d683838ab5019bd3dd9cbb6e045a00a8284a38))
* **notebooks:** run the VSI ramp in all three domains against a generated reference ([f2ce8c1](https://github.com/sogno-platform/dpsim/commit/f2ce8c16aef1c4af676263f04b7d76263b25b9de))
* **notebooks:** skip slow notebook tests in CI ([aae182c](https://github.com/sogno-platform/dpsim/commit/aae182cacfb96106d158ffa07c93c5c691ce6572))
* optimize simulation component execution ([a3eeec9](https://github.com/sogno-platform/dpsim/commit/a3eeec99b462270d6e8b38920706f09cfab5acf8))
* require a steady voltage before the opening in the DP switch case ([a843f63](https://github.com/sogno-platform/dpsim/commit/a843f63bd3ed92cb2c62775cb0b61e2d4fabaaf8))
* **solver:** reduce MNA RHS assembly and solve overhead + IEEE145 python test case ([78a794a](https://github.com/sogno-platform/dpsim/commit/78a794a18882f2cda2450d5d25a4a42936fc5898))
* **ssn:** clarify Norton stamping for mixed DP models ([752b1a0](https://github.com/sogno-platform/dpsim/commit/752b1a03b3f77cf416ef32f44eb1614a65a7766d))
* **ssn:** use V-type components and remove execution infrastructure ([cfac945](https://github.com/sogno-platform/dpsim/commit/cfac945299290e3932047d7f72fc1398fb28d607))
* standardize linear SSNs and archive deprecated models ([579015d](https://github.com/sogno-platform/dpsim/commit/579015d88ac2bb3daf9eb8e71d228d73b7f94a0e))
* validate three-phase SSN grids ([357f52e](https://github.com/sogno-platform/dpsim/commit/357f52e8bd1e7c43c57a0861dafe83a2979ef879))


### Fixed

* address PR 720 review findings ([6fc3bb7](https://github.com/sogno-platform/dpsim/commit/6fc3bb7971aef886a568f98426bc52ed6f03fcfe))
* allow more than 64 switches under system matrix recomputation ([c9a17ca](https://github.com/sogno-platform/dpsim/commit/c9a17cab4b854fb6061462b7123b36335253ad09))
* **binder:** build C++ examples for notebooks ([dcd3f73](https://github.com/sogno-platform/dpsim/commit/dcd3f73960a2cd6b6956d5287b9c1eee9a25e732))
* **binder:** install Python package in build tree ([7fcaac0](https://github.com/sogno-platform/dpsim/commit/7fcaac00758cc7f448179edf2a508021dd1374b8))
* **binder:** place Python package at build root ([97d9162](https://github.com/sogno-platform/dpsim/commit/97d9162dbdb36b06e9e0993327693aaa97306ab5))
* **build:** avoid GCC warning in minimal build ([9499c4c](https://github.com/sogno-platform/dpsim/commit/9499c4cbe25cd59d968b3c165e90f26375bc1c30))
* **ci:** align shunt direction and drop generator comparison ([d283214](https://github.com/sogno-platform/dpsim/commit/d283214d0abb4ed9b905dbd0f7e313192af6cb01))
* **cim:** honour whichever transformer magnetizing value the file provides ([df7e852](https://github.com/sogno-platform/dpsim/commit/df7e8523ed28f7a0667572fbfdd247747c47a19c))
* **cim:** specify transformer tap multiplier return type ([fa9b59f](https://github.com/sogno-platform/dpsim/commit/fa9b59f89070fc163e02bbda0817f24d70c9852b))
* **ci:** remove archived PCM bindings and update SSN params ([e41ec62](https://github.com/sogno-platform/dpsim/commit/e41ec62b191b70e09b3c7f9a74979909aa95e60f))
* **ci:** resolve notebook validation failures ([e1d8eef](https://github.com/sogno-platform/dpsim/commit/e1d8eefd11065fbff8ffe12de6708fdb20edd8b9))
* **dp:** align DP Ph3 Series Resistor initialization scaling ([4602202](https://github.com/sogno-platform/dpsim/commit/4602202f4f3e5797f6d658065d8a628345719887))
* **dp:** correct Ph3 power-flow initialization scaling ([dfde80c](https://github.com/sogno-platform/dpsim/commit/dfde80cea209717ae1a91fde22397465ddda4ef0))
* **dp:** fix DP Ph3 mixed SSN Norton stamping and initialization ([d50ac8e](https://github.com/sogno-platform/dpsim/commit/d50ac8e3cdd627394ea3d1fc832495e0148c95f1))
* **dp:** preserve full Norton matrix for mixed Ph1 SSN components ([c25369c](https://github.com/sogno-platform/dpsim/commit/c25369c189aa5a9893f64332c182eb4d679718fa))
* **examples:** align DP Ph3 inverter checks with peak scaling ([e162b95](https://github.com/sogno-platform/dpsim/commit/e162b95cc0847bc46cf0a44508bbe9c55369b07a))
* **mna:** clear stale sparse matrix caches ([b29e412](https://github.com/sogno-platform/dpsim/commit/b29e4129f7486843618d10c55568af4565e45966))
* **mna:** retain RHS stamp attributes ([e826b4c](https://github.com/sogno-platform/dpsim/commit/e826b4caf075b6b86f15a3e1896f967d99365f41))
* **mna:** sanitize solver profile filenames ([11233a7](https://github.com/sogno-platform/dpsim/commit/11233a7c8f31aa4e4a6bffdb87a5b9e4b1ae3be7))
* **mna:** support sparse right_vector in attribute printing and logging ([4ea28a4](https://github.com/sogno-platform/dpsim/commit/4ea28a44b1d91853e595097b89bba6d08a2c9f3c))
* **models:** add the timestep hooks on top of the RhsVector signatures ([614697e](https://github.com/sogno-platform/dpsim/commit/614697e041d77042d1be9efc9664b6230dab97d6))
* **models:** compute the EMT Ph3 RX load impedances once ([facc0ee](https://github.com/sogno-platform/dpsim/commit/facc0eef6644ef7d1952fc5bdc39ad320393500d))
* **models:** correct DP Ph3 capacitor initialization ([7eb721b](https://github.com/sogno-platform/dpsim/commit/7eb721bb35a8a81344ec5c05d11363bdcabb3938))
* **models:** correct DP Ph3 inductor resistor initialization ([2efee22](https://github.com/sogno-platform/dpsim/commit/2efee228721c70612a6fd2791625be0954e1324f))
* **models:** correct the EMT Ph3 RX load series-mode virtual node seed ([9fbfe4b](https://github.com/sogno-platform/dpsim/commit/9fbfe4b6816cc8bda622cf080e6b0ae8a051a082))
* **models:** correct the phase C sign in the SP::Ph3 voltage source stamp ([ee03ba0](https://github.com/sogno-platform/dpsim/commit/ee03ba041f575602480d5f3563fdde795146c6e8))
* **models:** Fix power flow initialization across all models in EMT and DP ([3a0a192](https://github.com/sogno-platform/dpsim/commit/3a0a192f4523e0cd6d60616cbddc74071be02a3a))
* **models:** guard the DP Ph1 RX load initial current and clone ([bad9450](https://github.com/sogno-platform/dpsim/commit/bad9450810a74e547837577976a99a336fb57e73))
* **models:** guard the generator lookup in initWithPowerflow ([8aac114](https://github.com/sogno-platform/dpsim/commit/8aac1147b59fb1d7285d0efe620315aa65d47b1a))
* **models:** honour the log level argument in the EMT Ph3 RX load ([4b45c4f](https://github.com/sogno-platform/dpsim/commit/4b45c4f597b37a9a777393907fe1bd127d5eae68))
* **models:** include the transformer magnetizing branch in the powerflow stamp ([a57dbee](https://github.com/sogno-platform/dpsim/commit/a57dbee40c2a52066f3db821bf919586a72b12f4))
* **models:** read the SP::Ph3 voltage source current as complex in all three phases ([dec9a9c](https://github.com/sogno-platform/dpsim/commit/dec9a9cfb6d5597025f70173c8d8783a90d7e29f))
* **models:** report transformer v_intf across the terminals and add v_impedance ([1ab82ad](https://github.com/sogno-platform/dpsim/commit/1ab82ade8a24da946892da745a84d16f603b6710))
* **models:** return the inertia constant from calcHfromJ ([77abcaa](https://github.com/sogno-platform/dpsim/commit/77abcaa9525d8677b9ee4cdc9679e3aaa1d29859))
* **models:** seed the EMT Ph1 pi line virtual node in node units ([2a6fecb](https://github.com/sogno-platform/dpsim/commit/2a6fecb85b930240792755f435b77eed6921d0a9))
* **models:** seed the transformer midpoint from the exact steady state ([1ccc93a](https://github.com/sogno-platform/dpsim/commit/1ccc93ac9dd8baeb884a40f734ea2a182e49f625))
* **models:** stabilize PF initialized generator models ([c6eb2a3](https://github.com/sogno-platform/dpsim/commit/c6eb2a3ae7392147300e2a7450cee80d6f7f0738))
* **models:** take the SP and DP Ph3 transformer current from the reference winding ([f86b05d](https://github.com/sogno-platform/dpsim/commit/f86b05d28aab1d5c5a181451628f40cef628a3a0))
* **notebooks:** select the CIM files each WSCC-09 notebook downloads ([f367a3b](https://github.com/sogno-platform/dpsim/commit/f367a3bc0f2de18a75f113bee70014811f01dbb2))
* **pybind:** suppress cppcheck argument default false positive ([afc9468](https://github.com/sogno-platform/dpsim/commit/afc94686ae07f9444639f53ff7957c3bea4a75e7))
* **pybind:** use explicit bool argument default ([8a86c81](https://github.com/sogno-platform/dpsim/commit/8a86c81878c9badebf5672eb8ddb33688a6bf706))
* **solver:** assign a VD bus type when a load sits at the slack bus ([4573db0](https://github.com/sogno-platform/dpsim/commit/4573db0869a8c83c9698114c65d909c2f55b4a6e))
* **solver:** remove std::cout where possible ([498263b](https://github.com/sogno-platform/dpsim/commit/498263b64590cee69375c84c700d81ef0ae48468))
* **solver:** tighten the default steady-state initialization accuracy limit ([4522b04](https://github.com/sogno-platform/dpsim/commit/4522b04bca20a20d72ad8f7b3e8deaab98eec4dc))
* **validation:** remove duplicate notebook conditionals ([0302a86](https://github.com/sogno-platform/dpsim/commit/0302a86356ead8303c023617f3422aa089e7eeb9))

## [1.4.0](https://github.com/sogno-platform/dpsim/compare/v1.3.0...v1.4.0) (2026-08-14)


### Added

* **models:** add an EMT::Ph3::SSN::InductionMotor with a test circuit ([fc512e4](https://github.com/sogno-platform/dpsim/commit/fc512e46c8b542cd049921459587d8cfea33d0e6))
* **models:** add more logging for motor ([6d5a86a](https://github.com/sogno-platform/dpsim/commit/6d5a86a7463deb7243c7d18298d1e84d5e14672f))


### Changed

* manage releases and version bumps with release-please ([29f1693](https://github.com/sogno-platform/dpsim/commit/29f16937d2e469d0807bf9f9e494e534c6de2e64))

## [v1.3.0] - 2026-08-14

### Added

- Generalized linear two terminal State Space Nodal component models (#406)
- Add generic EMT 3-phase two-terminal V-type SSN component (#472)
- Add variable SSN base and EMT 3-phase piecewise-linear inductor (#474)
- Add EMT::SSN ITypeSSNComps and classes for I-Type SSN (#489)
- Add FourTerminal_SSN classes (#500), also fixing the matpower.py import and the PF solver
- Generic Ph1 two-terminal linear SSN components for SP domain (#587)
- DP/SFA SSN: base classes and single-phase serial RLC component (#515)
- DP/SFA SSN: generic two-terminal V/I-type components (#516), adding single-phase validation and accuracy notebooks and a concept page for State-Space Nodal in dynamic phasors (#517)
- Add DP_Ph3 SSN base and generic components with examples (#541), adding notebooks, docs and base component pybind bindings (#542)
- DP: add Ph1 variable-SSN base for mixed real+complex state components (#544)
- Add DP::Ph3 mixed variable-SSN base (#578)
- Add automatic system matrix recomputation mode (#576)
- Add MNA state-space extraction and modal analysis (#478), supporting variable two-terminal SSN components (#488)
- Add GlobalDQ0 frame for state-space modal analysis (#497)
- Add state-space extraction for DP Ph1 components (#564) and for DP mixed variable SSN components (#571)
- Support EMT Ph3 and DP Ph1 composite components (#573) and switches (#574) in state-space extraction
- Add participation factors to state-space modal analysis (#537), adding right and left eigenvectors and named state metadata and exposing the modal participation results to Python
- Added Grid-forming Inverter, VCO and VoltageController (#560)
- EMT Ph3 SSN grid-forming inverter and automatic GFM controller derivation (#570), also making the CIM reader more robust
- Grid-connected grid-forming SSN inverter and IEEE 9-bus mixed example (#577)
- Feature: Added EMT classes GFL, refactored SSN_GFL and SSN_GFL_Split (#683), adding a common benchmark against the averaged-VSI state-space inverter
- DP: add averaged-VSI state-space inverter component (#545), adding a cxx example (#546) and a cross-domain validation notebook (#547)
- Add DP::Ph3::AvVoltSourceInverterStateSpace (#579), adding negative-sequence current control (#592) and unbalanced single-line-to-ground validation (#586)
- Feature: New exciter models (#402)
- Feature: New PSS (#486)
- Feature: steam turbine governor and base governor and turbine (#491), and hydro turbine governor (#492)
- feat: integrate TurbineGovernorType1 with SynchronGenerator and add Python bindings (#490)
- Feature: sg controllers validation and tests notebook (#494)
- SP SynchronGenerator: add reactive-power limits Qmin and Qmax (#535)
- DP_Ph3_PiLine, EMT_Ph1_PiLine and Ph3 diakoptics functionality (#436)
- Add DP_Ph1_Shunt and EMT_Ph3_Shunt components (#550)
- DP_Ph3: add CurrentSource (#538), taking an independent per-phase reference in VoltageSource and CurrentSource instead of a single value rotated by a hardcoded 120 degrees
- Add DP::Ph3::Switch three-phase matrix switch (#583)
- Feat: Add Scalar EMT DC Components (#630)
- Decoupling ITM (#423)
- feat: sparse-Jacobian powerflow solver with KLU refactorization reuse for large grids (#514)
- PFSolver: enforce generator Q-limits via a PV to PQ outer loop (#536)
- feat: configurable PFSolver base-power fallback and working max-iterations setter (#552)
- Diakoptics development: KLU-based subnet solving with localized system matrices (#513)
- feat: opt-in filter for out-of-service equipment and isolated buses in matpower reader (#553)
- Feat: Add option to map synchronous machine to ideal voltage source in matpower (#601)
- Implement functions for mapDisconnector and mapBreaker (#556)
- Add IEEE 9-bus 4th-order SG examples in SP, DP and EMT (#575)
- Build and publish Windows wheels (#633)
- Feature: auto-generate .pyi stub files for dpsimpy via pybind11-stubgen (#495)
- docs: add CONTRIBUTING.md and a notebook output compliance check (#509)
- Add attribute usage guidelines (#503)
- docs: document MNA solver and component initialization (#505)
- Document the DP::Ph1 (#549) and DP::Ph3 (#591) averaged-VSI state-space inverters
- Add code owners for state-space source files (#481)
- ci: add multi-stage LLM PR reviewer (#594), tiering the models across finders and escalating verify gates (#595)
- ci: enforce conventional commits for commit messages (#607), checked by CI and by a commit-msg hook
- add: run binder container test by running examples/villas/dpsim-file.py (#645)

### Changed

- Refactor EMT 3-phase state-space inverter to variable SSN (#477)
- PFSolver: zone-based base voltage verification, configurable tolerances, and matpower Q-limit fixes (#543)
- Refactor: remove duplicate initialize(mFrequencies) calls and migrate SVC to CompositePowerComp (#511)
- refactor: shared elementwise complex-product helper (#584)
- SystemTopology: derive mComponentsAtNode instead of hand-maintaining it (#638)
- Migrate Python project config to pyproject.toml (#485)
- chore: strip saved outputs and backfill cell ids across all notebooks (#605)
- docs: restructure the documentation and close the coverage gaps (#619)
- docs: expand task scheduling page (#506)
- update: improve .gitignore coverage (#483)
- Changed where the container workflow runs to a private runner (#465)
- Fix: Bumped CI to node 24 actions (#484)
- ci: cancel superseded workflow runs via concurrency groups (#534), so a re-push cancels the in-progress run
- ci: patch and dev suffix for Test PyPI publishes (#565)
- Analyze fork PRs with SonarCloud without exposing secrets (#593)
- ci: run every workflow from a single CI entry point (#661), and run fork pull requests through the same pipeline as the rest (#674)
- ci: cache the container images in the registry instead of the Actions cache (#672)
- ci: resolve pyproject extras with uv instead of pip-tools (#650), and resolve Python dependencies with uv in the Rocky container (#651) and in the remaining images and scripts (#670)
- build(python): drop 3.9 and build wheels for 3.14 (#681), documenting the supported version matrix and the Windows wheel limits on the install page
- CODEOWNERS: update for the next release (#637), applying the removal and ownership requests collected from the maintainers and repointing the paths that moved
- fix(ci): drop the build-time Python dependency layer from the manylinux image (#648)
- test(examples): skip WSCC 9-bus switch notebook while its reference URL is dead (#665)
- ci(llm-review): stop repeating findings on every push (#676)
- Scope cpp:S5184 out of the pybind bindings in the Sonar configuration (#678), since it targets unnamed RAII temporaries and the py::class_ registration idiom holds no resource
- Bump picomatch and postcss in /docs/hugo (#464, #471, #599)

### Removed

- Remove outdated roadmap (#463)

### Fixed

- Fix EMT 3Ph Switch behaviour for Matrix Recomputation (#419)
- Fix angle conversion in Math::polarDeg (#473)
- Fix pybind on windows builds (#470)
- Fix Windows build with std::filesystem (#480)
- fix: TurbineGovernorType1 initialization attributes (#493)
- fix: virtual node ordering for composite components (#496)
- Bugfix for 2 minor issues in DiakopticsSolver (#507), and fixing collectVirtualNodes to recurse into subcomponent virtual nodes (#523)
- fix: PF Newton-Raphson globalization and matpower reader and notebook CI fixes (#512)
- fix: correct N0.V filter in DP_CIGRE_MV_withDG_withLoadStep notebook (#510)
- fix: SP::Ph1::Capacitor produces NaN admittance for zero capacitance (#519)
- fix: guard PF convergence check against non-finite mismatch (#520)
- fix: refresh matrix-node-index cache after terminal swap in SP Transformer PF (#521)
- SP power-flow: remove dead isinf guards and unused capacitor fields (#525), rerouting them through Math::isFinite, which survives the -Ofast build, and through the logger instead of std::cout
- SP transformer: fix snubber NaN from missing or invalid rated power (#532), sizing the matpower transformer rated power from the branch rateA
- fix: add missing Shunt branch to PFSolver::determineNodeBaseVoltages() (#551)
- fix: exclude MNA fallback shunt from standalone PiLine powerflow stamp (#555)
- feat: restore EnergyConsumer SSH-derived P/Q reading in CIM reader (#554)
- fix: CIM reader PQ-generator mapping and slack voltage unit bug (#558)
- fix: ExternalNetworkInjection voltage target unit disambiguation (#562)
- DP: fix double carrier-shift in MixedVTypeVariableSSNComp init (#567)
- fix(models): linearize the SSN grid-forming inverter analytically (#642)
- fix: re-pivot fully when no variable matrix entries are declared (#644)
- SystemTopology::removeNode: remove connected components too (#621), and removeComponent: drop the component from mComponentsAtNode too (#634)
- pybind: restore SystemTopology.add as a deprecated alias (#622)
- fix(cmake): stop passing GCC optimization flags to MSVC (#641)
- fix(build): pin the wheel build to the target interpreter for pybind11 (#649)
- fix(docker): build libcimpp from source on ARM64/macOS (#610)
- fix: missing links related to suitesparse (#482)
- fix(test): unbreak notebook collection and pre-commit on master (#652)
- fix(ci): publish sogno/dpsim:dev-vscode and use it for the devcontainer (#659)
- ci: LLM reviewer verify stage keeps missing-SPDX findings (#596), and handles oversized diffs and unresolvable inline lines (#597)
- ci: fix Sonar scan metadata resolution for fork PRs (#598)
- fix(ci): let the approved fork gate check out fork pull requests (#671)
- fix(ci): stop building the images against the RWTH GitLab (#673)
- fix(ci): install libxil in the manylinux image from GitHub (#675)
- Zero-initialize the turbine governor parameters (#678)
- Move instead of forward the by-value attribute dependencies (#678)
- Drop the spaces around the LABEL assignments in the shmem image (#678), which collapsed all four labels into a single one carrying the rest of the block as its value
- restore github hosted runners in workflows (#682)

## [v1.2.1] - 2025-12-10

Note: this version only includes a fix to the publishing workflow. See v1.2.0 for relevant changes since the last v1.1.1

### Fixed

- TestPyPI and PyPI were part of the same job, solved a mixup/reuse of attestations (#459)

## [v1.2.0] - 2025-12-10

### Added

- Added this CHANGELOG.md file to track changes in the project.
- Adapt DPsim to deploy it in Mybinder (#323), moving Dockerfile to new .binder folder and adding job for building the binder Dockerfile.
- Add Code Coverage Report (#395), adding codecove badge and updating yaml file for code coverage.
- Add CODEOWNERS (#290)
- Add pre-commit (#352, #361, #363, #377, #382, #383, #385, #386) to harmonize code
- feat(cmake): Add install target (#381)
- New queueless VILLAS interface / improve real-time performance (#316), creating DCGenerator in VoltageSource only if special setParameters is used and not always when the frequency is 0 (avoiding regressions), and adding DP_PH1_ProfileVoltageSource used for the villas / fpga interface.
- Reuse conductance stamp code (#306), adding functions in MNAStampUtils for stamping value as a scalar matrix.
- Supress a warning treated as an error in MSVC (#280)
- update contact details (#254), updating contact details.
- Add support for CMake `find_package` and rename "KLU" dependency to name of actual library "SuiteSparse" (#380)
- Addition of EMT::Ph1::Switch component (#312), adding test notebook for VS_SW_RL1 circuit in EMT, DP and SP and fixing initialization.
- Linear SSN (#175), making EMT::Ph3 CurrentSource and SSN Full_Serial_RLC usable in pybind with implementation and declaration adjustments for EMT Ph3 CurrentSource.
- Implement decoupling line emt ph3 (#422), improving nine bus decoupling example with 3ph decoupling line and adding test for decoupling line Ph3 to Line.ipynb example.
- VILLASfpga cosimulation development (#325), adding n-eiling as codeowner of /dpsim-villas and fixing MNASolver to start loggers for vectors.
- Villas Interface: Improve FpgaExample (#299), allowing different topologies to be tested and updating VILLAS_VERSION in Dockerfile.
- Nix packaging (#357), adding GitHub CI workflow for building DPsim with Nix and Nix packaging.
- chore: update docs on real-time and VILLASnode interfaces (#335)
- Add dpsimpyvillas module to the CMake targets and include it in the Python wheel, using the correct Python install dependencies (#449)

### Changed

- Change python to python3 to run the building for pypi (#272)
- Disable code coverage in linux-fedora-examples on workflow (#412)
- editorconfig: set C++ indentation size to two (#295), setting it twice.
- Move pytest.ini to pyproject.toml (#348)
- Reduce attributes number (#388), declaring nominal/base voltages as Real instead of Attribute<Real>.
- Replace CentOS badge with RockyLinux badge (#282)
- villas: Use Python dictionaries for defining VILLASconfig files (#343)
- Change default linear solver to KLU (#250), fixing logging statements by using macros and removing explicit choice of SparseLU from cxx examples.
- Update WSCC_9bus_mult examples and implement splitting examples in DP and EMT (#322), removing SP_Ph1_CurrentSource component and fixing path to CIM files in decoupling line diakoptics example.
- Upgrade Fedora dockerfiles to v42 (#387), fixing KLU Adapter varying entry index check and adding libre to Dockerfile to fix one of the real-time errors using villas.
- Add new action using the build wrapper from sonar directly (#296)
- Allow builds without nlohmann/json library (#362)
- feat(ci): Use trusted / OIDC publishing to PyPi.org (#375), only attempting upload to PyPi for pushes to master or tags.
- Fixes to documentation and README, adding extra details about installation methods, contribution guidelines and how to try DPsim (#457).
- Update documentation and packaging metadata contact information, add CONTRIBUTORS file and GitHub Discussions link, and improve contributor/community guidance (#429, #413).
- Extend the changelog to include entries for older release versions and previously unreleased changes (#430).
- Use the DPsim manylinux container for building the Python package and skip RC versions when publishing to PyPI.org, while still publishing RC versions to TestPyPI (#451).

### Removed

- Remove commented out code (#390)
- Remove further RWTH gitlab dependencies (#261)
- Remove Python versions 3.6 and 3.7 for PyPi upload (#229)
- Disable test actions for PRs (#237)
- chore(cmake): Remove deprecated options (#342)
- Remove outdated and broken GitLab CI pipeline (#347)

### Fixed

- 5th Order Synchronous Generator (#230), fixing some minor details and adding SG5Order to CIM Reader in DP and EMT domain.
- Adding correct logger usage (#411)
- dpsim-villas: fix hardcoded paths (#327)
- Enable compilation in gcc 14 and clang 18 (code fixes) (#294)
- feat(cmake): Allow disable LTO builds (#341), adding WITH_MARCH_NATIVE option to enable native host arch builds.
- Fix consistency of calculations at first time step (#210), using Ph3 RMS quantities for initialSingleVoltage in EMT domain and adding macro DOUBLE_EPSILON.
- Fix docu issues (#310), substituting duplicate ODESolver with DAESolver in dpsim_classes_simulation.svg.
- Fix docu pipeline (#333)
- Fix initialization rxload (#241), fixing current initialization of EMT RXLoad.
- Fix module dpsimvillas (#401), fixing ambiguous use of VoltageNorton->SetParameters and fixing examples for realtime and CIM usage.
- Fix power flow initialisation of synchronous generators (#238), fixing pybind double definition of components_at_node and enforcing domain argument for initWithPowerflow.
- Fix rocky workflow due to changes in the profiling triggering (#305)
- Fix some capitalization (#351)
- Fix sonar scanner errors due to Java deprecated version (#265)
- Fix submodule initialization for CIMpp in Dockerfiles (#331), fixing it twice.
- Fix the profiling workflow (#399)
- Fix VILLASnode in Dockerfiles (#292), updating VILLASnode version in Dockerfile.manylinux and in other Dockerfiles.
- Fix workflow: option for parallel in make and error in publish to PyPI (#303)
- fix(cmake): Show feature summary even if not Git info is available (#379)
- fix: MNASolverPlugins examples (#346), fixing include paths of MNASolverPlugin examples and wrapping extern c in preprocessor condition.
- Fixes to the doxygen documentation INPUT line (#264)
- Fixing inconsistent switch attribute names in Base::Ph1::Switch and Base::Ph3::Switch (#418)
- Fixup whitespaces (#350)
- Hotfix: missing simulation stop (#247), adding missing stop function in the Simulation using pybind.
- pybind: Errors when compiling with clang (#334), fixing rocky container and updating villas version, fixing fedora container error in mosquito install and updating villas version.
- Reuse code for MNA matrix stamp operations (#297), logging stamping in MNAStampUtils and reusing admittance stamping logic for SP R,L,C components.
- Reuse stamp code for EMT synchron. generators (#315), adding matrix stamp functions with optimized logic in MNAStampUtils and fixing stamping of full matrix.
- Revision of power flow solver (#284), fixing PFSolver and minimizing file changes.
- Trigger actions for PRs and pin the version of libcimpp (#329), pinning libcimpp version in containers and cmake and triggering relevant workflows on pull_request event.
- Update actions in workflow and improve parallelisation and cache handling (#298), changing the profiling execution to manually triggered and enabling parallelisation with reorganized cache.
- Bump braces from 3.0.2 to 3.0.3 in /docs/hugo (#304)
- Bump postcss from 8.4.20 to 8.4.31 in /docs/hugo (#281)
- Bump version of black & black jupyter to 25.11.0 (#421)
- Bump yaml from 2.1.3 to 2.2.2 in /docs/hugo (#215)
- fix clang compilation and FPGA integration (#293), fixing clang compiler errors and adding clang compilation to CI.
- Fix CMake typos and style (#376)
- Fix GitHub actions workflow for publishing to PyPi (#355), building with newer CMake versions and simplifying triggers for workflows.
- Fix realtime datalogger (#400), adding example notebook for tests and pybind bindings.
- fix std::max behaviour in simulation.cpp for windows build using CMake (#408), fixing issue where windows.h breaks standard C++ behaviour of std::max.
- Fix the villas examples workflow (#319), adding supplementary cache and testing cache deletion.
- Fix Windows and Rocky/Clang builds (#360), fixing Windows builds with newer CMake versions.
- fix(ci): Attempt to fix PyPi package publish (#353)
- fix(ci): Fix tag of pypa/gh-action-pypi-publish action (#354), fixing the tag twice.
- fix(cmake): Fix code-style (#356)
- fix(deps): Add support for newer Spdlog versions (#340), adding missing #pragma once.
- fix(docs): Fix typo and wrong diff (#337)
- fix(examples): Only build Fpga9BusHil example if build with CIMpp (#338), applying it twice.
- fix(style): Remove duplicated typedef (#339)
- python: Harmonize comment style (#349)
- chore(deps): Bump pypa/gh-action-pypi-publish from 1.12.4 to 1.13.0 in /.github/workflows (#405)
- Update villas version (#245), updating python command to python3 in test-villas-examples actions and removing libwebsockets installation from source.
- Use clang-format to format the whole codebase (#278), fixing missing includes and moving development scripts from configs/ to scripts./
- chore (deps): update to CIMpp rpm/deb install + bump VILLAS (#404), updating cmake fetch and finding of libcimpp and fixing dependent files and CIMReader.
- fix: Cleanup code-style of setup.py (#336)
- Reactivate VILLAS support in the MyBinder Python packaging workflow and fix related compilation issues when using dpsimpy with VILLAS-enabled containers (#450, #434, resolves #445).
- Create a symlink in the manylinux image to the install path of the OpenDSS C library to fix Python packaging and runtime loading issues (#448).
- Link DPsim to VILLAS libraries via CMake to fix missing linkage in VILLAS-enabled builds and examples (#447).
- Make the Fedora release workflow wait for the dpsim-dev container build to avoid race conditions in the release pipeline (#446).
- Security fix for the profiling workflow, avoiding passing commands as inputs to scripts in the profiling job (#455).
- Security fix for the VILLAS workflow, preventing commands from being passed as raw inputs into the shell (#454).
- Adapt the Sonar workflow to avoid deprecated secret checks so that scans still run for pull requests from forks (#456).
- Fix the Sonar workflow by bumping the action to the supported v6 version and adjusting configuration (#439).

## [v1.1.1] - 2023-07-13

### Added

- Add latest publications to website (#161)
- Introduce a common subclass for composite components (#177), adding comments for empty method implementations and renaming systemMatrixStamp methods for sparse matrices.
- Build and push RockyLinux image (#148)
- Update and expand documentation (#159), adding documentation on MNASimPowerComp and subcomponent handling.
- Introduce common base class MNASimPowerComp (#178), fixing merge errors and addressing SonarCloud issues.

### Changed

- Unify subcomponent handling and call MNA methods through the parent (#141)
- Move documentation to main repo (#154), adding hugo website files and moving content from dpsim-docs repo.
- Refactoring of direct linear solvers in MNA solver (#171), addressing further pull request comments and adding fetching of minimized suitesparse.

### Fixed

- Configurable linear solver (#199), addressing further pull request comments and processing default configuration options.
- Fix EMT_Ph1_Inductor initialization (#134), using Modelica results for validation and adding current validation in example VS_RL1.
- fix hugo website deployment (#158)
- Fix missing 'this' in logger macros (#217)
- Fix network frequency modulations and vsi snubber comps (#218), fixing some logging issues and trafo instantiation in dp and sp vsi for proper snubber comps.
- Fix various issues related to attributes (#140), addressing SonarCloud code smells and moving method implementations into source files.
- Profiling based optimisation (#194), addressing pull request comments and applying switched component stamps.
- Resolve FIXME comments (#142), addressing SonarCloud issues and renaming mMechPower attribute.
- Cleanup of CMake and Docker files (#168), adding missing libcimpp dependency for cimviz and comment explaining CMAKE_POLICY_DEFAULT_CMP0077.
- Deploy docs to FEIN website (#160), fixing repo url and subdir.
- fix and update documentation (#165), updating Contribution Guidelines and Roadmap.
- Fix implementation of exciter, new turbine governor model and refactor VBR models (#120), applying minor fixes and replacing validation notebook of reduced order SG models.
- Reduced-order syngen models (#213), removing unused variable in MNASolverDirect and unused methods/variables of MNASyncGenInterface.

## [v1.1.0] - 2022-12-09

### Added

- Add a basic VS Code devcontainer configuration
- add cppcheck for use in github actions, updating Dockerfile and install shell scripts and adding docker-compose for dpsim-mqtt examples.
- Add cps files to dpsim repo
- add deployment to gitlab pages
- add missing file headers, updating copyright year to 2021.
- Add new working mqtt example
- add notebook checking powerflow of ieee lv, adding notebook checking powerflow for cigre mv.
- add pillow dependencies to centos dockerfile
- add powerflow cim example
- add villas import example, using PQ attributes in SP load.
- add vsi model and examples
- allow vd, pv and pq comp at the same bus, setting bus type to vd, updating submodule grid-data and updating syngen model in sp1ph.
- avoid deadlock, adding log prefix and console logger for simulation and shmem interface.
- docker: add entry page to docker image, copying examples into image and starting Jupyter Lab by default.
- made all power components set parametersSet flag, adding setParameters flag and function with new constructor.
- python: add missing Compontents (closes #118)
- require only cmake 3.11 and make policies requiring a newer version optional
- shmem: update Python examples, allowing exporting of attributes with name & unit.
- sphinx: add sections in reference
- update cps, only declaring node templates in cpp for win and adding description type to setup.py.
- update steady state init and add logging

### Changed

- cmake dependent opt causes problem with cim
- cmake: use cmake_dependent_option() to avoid caching issues
- Create vnodes in pcomps instead of MNA solver and differentiate between 1ph and 3ph for the simNode assignment.
- flush spdlog after sim initialization, switching case for python log level and adding function to get current voltage.
- force gcc 11 in manylinux image
- initialize frequencies in SystemTopology
- Merge branch 'development' into 'master'
- Merge branch 'master' into multisampling, updating notebooks and gitignore.
- Merge branch 'patch-1' into 'master'
- Merge pull request #60 from JTS22/python-spdlog
- MNASolver: Increase maximum switch number to theoretical limit
- move libcps to models
- notebooks: clear results
- run autodoc on python submodules
- run page deploy on dedicated branch
- silence experimental fs visual studio warning
- started working on developer documentation
- Trigger PyPi-Workflow for tags (#151)
- update 9bus parallel notebook
- update cps, updating shmem distributed direct nb and shmem direct examples.
- update file headers and replace gpl with mpl in most files
- update inverter notebooks
- update shmem example of cigre mv
- update submodules path, updating dpsim results path in notebooks.
- rename Terminal, renaming TopologicalComponent and Node class.
- disable cim and render if deps not available, removing obsolete cim reader includes and working around github permission issue.
- update ci, restructuring sphinx doxygen docs and removing notebook related sphinx cmake.
- update cps, merging master and restructuring notebooks.
- update docs url
- update global scope of SynGenTrStab examples, adding Events category to examples and splitting examples in two categories: components & grids.
- update install script and new dockerfile, updating docker dev and using libxml instead of libexpat in cimpp.
- update shmem examples, using new cpp export methods in python interface and adding jupyter requirements file to docker fs.
- updated installation instructions, showing cmake invocation during setup.py and allowing setting CMake options via envvar.
- use correct minimum cmake version (3.13 instead of 3.12) because Policy CMP0076 requires 3.13, using different cache key for build with and without cuda and making CI build with CUDA support with CUDA dependencies in Dockerfile.dev.
- use updated dpsim-villas and villas-node versions, removing pipeline build caches and updating fedora and pybind versions.

### Deprecated

- moving old examples into villas-deprecated folder.

### Removed

- disable macos build
- harmonize namespace aliases of std::filesystem, removing useless printing of working directory in examples.

### Fixed

- add sst model and fix powerflow
- append .git to all module urls, fixing path to cim grid data and updating README.
- examples: fix notebook bin path, considering load "P" attribute in PF during simulation.
- fix brief class descriptions of reduced-order vbr models, fixing sp shift and adding grid voltage evaluations in validation notebooks, fixing cmd options after rebase.
- fix cim path for shmem example of cigre mv
- fix cmake policy warning
- fix dp ph3 voltagesource stamp
- Fix dpsim-villas version tag, using new villas version.
- fix GPLv3 logo (closes #125)
- fix load profile generation for different time steps in cigre shmem example, fixing cim files path and extending CLI options.
- fix minimal dockerfile
- fix powerflow with load profiles and use csvreader instead of loadprofilereader
- fix rxload initialization
- fix sourcevec writing and update villas-dataprocessing
- fixing mechanical torque as attribute after rebasing, adding logging of indices of varying matrix entries for reduced order VBR models in DP and EMT and adding smib reduced order load step examples.
- Merge branch 'debug-msp-example', updating cps and adding notebook with CS RL1 circuit.
- merge master, updating cps and using cmake_dependent_option() to avoid caching issues.
- MNASolverFactory.h: Only use Plugin Solver if activated, adding *.so to .gitignore and making MNASolverPlugin optional and deactivated on windows.
- python: fix invalid return value for Node::setInitialVoltage()
- spdlog macros, fix simNode assignment of vnodes, set links to master branch
- switch shared library off to fix dpsim_python, updating editorconfig and adding numpy cmake option again.
- update cps, ignoring attributes if index is larger than length and updating 9bus ctrl shmem example.
- update cps, fixing error in WSCC 9bus notebook and fixing feature notebooks.
- update readme, fixing shm python example and adding removed FindSphinx cmake file.
- update tlm comparison notebook, adding correct phase shift to transmission line and adding emt decoupling wave line model.
- use correct attribute dependency, making the phase changeable through mVoltageRef and using member variables for attribute access.
- use image for devcontainer, setting manual trigger for container workflow and fixing devcontainer.json.
- use initialization list for mZigZag, adding comments on voltage source behaviour and removing constructor for removing the SignalGenerator.
- add comments, adding another export to Simulation::sync and increasing timeout to allow dpsim to catch all mqtt messages.
- add link to build notebooks
- enable tests for pull requests, updating sonar settings and adding sonar cache and multithreading.
- examples: reduce sim time because of CI duration, fixing find pybind python in cmake.
- fix .gitlab-ci.yml to include correct path to rocky Dockerfile, fixing docker labels and removing duplicate needs statement.
- fix build badge
- fix doc gh-pages deployment
- fix emt ode syngen model, using systemtopolgy initFromPowerflow in examples and setting initFromNodes for MNA solver.
- fix file paths in notebook, updating notebook to use the new attribute system and exposing the entire attribute system to python.
- fix gitlab ci using old docker syntax (#147)
- Fix PyPi-Upload CI workflow (#149), finding Python3 instead of Python and updating container workflow actions.
- fix set pattern in scheduler, setting log pattern in scheduler and merging master.
- fix submodule build: throwing only warning when git version unavailable
- include Magma in Dockerfile, cleaning up gitlab-ci.yml, fixing GPUMagma inverse permutation bug and adding Magma based MNASolver.
- keep governor and exciter params separate from machine params, adding governor and exciter test examples for 9th order syngens and fixing exciter of dcim syngen.
- merge 1ph-refactoring, updating cps and fixing cpp 9 bus nb.
- Merge branch 'test-villas' into 'master', updating repo link in build docs and shmem example nb.
- Merge pull request #39 from stv0g/ci-minimal-build
- Merge pull request #46 from stv0g/ci-minimal-build
- minor tweaks to gitlab-ci
- move imports into cpp files, removing binary dir include for dpsimpy and clarifying Cpp version change.
- output dpsimpyvillas into top-level build directory, exporting complex attributes instead of matrices
- pybind: remove superfluous includes, removing unused VILLAS_VERSION variable from docker and allowing building examples without CIM support.
- re-enable notebook test, re-enabling example and adding missing test examples.
- reactivate continue_on_error parameter, adapting cigre mqtt example to run in pipeline and adding test for dpsim-mqtt-cigre example.
- refactor to store cli options as string
- remove cmake copy image, updating grid-data and examples with new grid data path.
- remove debug info from workflow, removing redundant jobs from gitlab and cleaning up dockerfiles.
- remove obsolete gitlab CI jobs, generating sphinx docs for new python interface.
- Revert :Fix compilation without libcimpp and minor tweaks to CMake code-style
- skip tests for old notebooks, adapting quickstart guide to dpsimpy and triggering actions on push to any branch.
- Use read-the-docs sphinx theme

## [v1.0.0] - 2019-04-15

### Changed

- Merge branch 'dae-solver-test' into 'development', adding documentation on real-time execution of DPsim (closes #108) and merging development into dae-solver-test.
- Merge branch 'gen-arkode' into 'development', updating Simulation.cpp and DataLogger.cpp.

### Fixed

- Continued to fix odeint example problem, adding example program for odeint based on DP_SynGen_dq_ThreePhFault of Arkode and first implementation of odeint solver class.
- Fixed initial value setting of odeint solver
- adaptations for DQ SynGen class split, merging branch 'development' into parallel and updating cps submodule.
- fixes for clang, adding parallel multimachine benchmark and fixing memleak in ODESolver.
- ifdef for sim_ode, updating .gitmodules and cps.
- include nbs in docs
- merge powerflow, applying minor logging fix in cigre mv powerflow test and writing config of data sent via villas.
- update cps, merging branch 'development' into powerflow-integration and updating dockerfile.dev.

## [v0.1.6] - 2018-11-04

## [v0.1.5] - 2018-11-03

### Added

- add missing _dpsim module to binary Python packages
- cmake: only integrate interface code if the platform supports it, adding more parameters to DPsim::RealTimeSimulation::run() and moving timer creation into {create,destroy}Timer().
- docker: enable jupyter widgets
- python: add missing invocation of loggers to python simulation loop, adding proper reference counting for logged Components/Nodes.
- python: add missing progressbar package as dependency, pausing and resuming simulation asynchronously and adding more async events.
- update CPS submodule, providing synchronization settings per interface and making start script executable.
- updated cmake files for cimpp, including cimpp submodule in make files and adding libcimpp as submodule.
- updating cps, updating freq and load step example and removing NZ publication example.
- updating emt example, merging branch 'development' into msv-pra and updating examples.

### Changed

- flush data logs on simulation end, updating notebooks and raising error when dpsim.Simulation.run() is used with an already running event loop.
- Install expat dependency and execute setup
- Merge branch 'redesign_cimreader' into 'development'
- merge updated circuit examples, updating examples.
- python: do not fail load _dpsim.Interface (closes #93), reverting "comment out interface python class".
- python: separate EventChannel in header/source
- updated copyright year in C++ example
- merge changes into development, updating .gitlab-ci.yml and deactivating windows build until we have a runner again.
- merging changes in mna solver, using new DataLogger and making MNASolver not rely on CIM::Reader.
- merging changes into development, merging branch 'refactor-move-cps' into 'development' and not crashing if there are no CIM tests.
- merging new commits from development and node-terminal update, updating CPowerSystems submodule and refactoring Add{Excitor,Goveronor} -> add{Excitor,Goveronor}.
- Update Build.rst
- updating libcps, merging attribute test and merging redesign-simulation into development.
- shmem: libvillas-ext has been obsoleted by libvillas, simplifying dpsim.Simulation.run() and fixing error messages in CPS::Python::Component:getattro().

### Fixed

- Adapted DAEsolver to new node/component structure and removed IDA dependency of Simulation file, making Residual function static and integrating DAE into Solver structure.
- docker: add Dockerfile for building a ready-to-run version of DPsim, fixing RPM dependencies and building RPM packages.
- docker: use fedora 29, fixing compilation without VILLASnode in python.
- fix DPsim logo in README.md
- fixing namespaces in simulation.cpp, updating CPS submodule for fixing linking errors and moving Python bindings for components to CPS.
- last buf fixes before merging, improving usage infos for command line args and adding missing header file.
- Merge branch 'development', changing shmem ids and increasing simulation time in wscc.
- python: fix logging of node voltages (closes #97)
- update CPS submodule, fixing attribute names in examples and python tests.
- fix windows build
- fixing CIM test yml, xfail for larger CIM example and removing TopologicalIsland from examples.
- Fixing parallel support of node indices and CIM, removing deprecated line load test and fixing network description without node objects.
- fixing segfault in mna solver when getting nodes, adding new examples and updating cps.
- Merge branch 'development', merging generator examples and updating cps.
- python: add some documentation to factory functions, fixing unit tests and changing NULL -> nullptr.
- tests: renamed python script in order to be selected by pytest, updating Python version of ShmemDistributedDirect test and refactoring examples for new lambda interface.

## [v0.1.3] - 2018-02-21

### Changed

- Update CMakeLists.txt
- refactor: DPsim::Components::Base -> DPsim::Component (closes #44), renaming "EMT_VoltageSourceNorton.{h, cpp}" to "EMT_VoltageSource_Norton.{h,cpp}" (see #43).

### Fixed

- fixed mistakes after merging, using SynGenSimulation for VBR simulation and integrating new DP VBR model with nodal analysis.
- Merge branch 'fix-transformer' into development merge, fixing CIM reader and example and applying minor changes in logging.
- examples: disable another failing CIM test, disabling broken IEEE-9-bus CIM test and refactoring mSeq -> mSequence.
- version bump, fixing url and image links in readme.

## [v0.1.1] - 2018-01-12

### Added

- added missing license and copyright headers (closes #23)
- TurbineGovernor: Added init function to initialize governor variables
- Update DP_ResVS_RXLine1.cpp, merging branch 'development' into 'shared-factory' and applying smaller cleanups.

### Changed

- do not use shared_ptrs for simulation Loggers
- Update .gitlab-ci.yml
- Update FaultSimulation.cpp, updating Simulation.cpp and merging branch 'development' into 'refactor-component-element-naming'.
- updated logdataline, fixing capitalization of filenames and excluding certain parts from Doxygen as they break Breathe.

### Removed

- refactor: rename namespace "DPsim::Component" -> "DPsim::Components", removing default constructor from components and naming base class files "Base_*.h".
- simulation: remove obsolete Generator test classes, simplifying expression and fixing real time simulation support in python.

### Fixed

- examples: fix hardcoded path (this is still ugly), installing libraries to correct location on Fedora and adding setup.py for installing / packaging with setuptools.
- fixed test builds
- Merge branch 'python-log' into 'development', fixing Python CI test and python ctor of Simulation class.

## [v0.1.0] - 2017-12-26

### Added

- changed newNode to node3, adding comments to header files of capacitor, ideal voltage source, inductor, inductor2 and voltSourceRes and adding documentation for ideal and real voltage source.
- created new components classes
- loglevel filter, updating study scripts and adding svg figures.
- Merge branch 'dev-vsa' into 'master', adding figures for synchronous machine and synchronous generator figure.
- Merge branch 'dev-vsa' into 'master', changing capacitor and inductor in simulation models and updating figure of inductor model.
- merge dev-mmi into master, documenting EMT DP comparison and first version of comparison between EMT and DP.
- moved Simulink models to other repo, adding folder DPsimReferenceExamples and deleting folder SimulinkExamples.
- Update LICENSE, adding license.
- VBR DP, merging branch 'development' and adding logo.
- Added omega_base to the equations of trapezoidal rule and implemented trapezoidal rule with current as state variable, implementing trapezoidal rule with flux as state for EMT and correcting mistake in equation of ifd.
- Created voltage behind reactance model - in construction, adding trapezoidal rule to DP synchronous generator and merging branch 'rt-exceptions' into development.

### Changed

- DP VBR working
- Merge branch 'development', merging master into dev-mmi merge and updating matlab scripts.
- Merge branch 'master' of git.rwth-aachen.de:PowerSystemSimulation/DPsim merge
- Update README.md
- VBR euler, adding matlab script to compare plecs with c++ results for synchronous generator and only compiling shmem/RT parts on Linux.
- VBR model - simulation of steady state
- adjust CMakeLists.txt, merging branch 'development' and merging branch 'cim-xml' into development.
- Merge branch 'dev-vsa' into 'master', updating LinearResistor.cpp and BaseComponent.h.

### Removed

- deleted vs project files, cmake works now in vs, adding vs folder to gitignore and deleting vs installation md file, updating build.rst.

### Fixed

- added GPLv3 headers to source files (closes #9), moving Source/Examples to Examples/ and treating unused variables as errors in Clang.
- Created Ideal Voltage Source EMT and fixed "virtual node", simplifying models with operational and fundamental parameters.
- fix compiler warnings (closes #15), creating simplified model of synchronous machine and making all generator models use SynchGenBase.
- implemented exciter and turbine to VBR DP model, fixing mistake in fault clearing function and adding Turbine Governor model.
- pass matrices via reference to silence compiler errors, adding Dockerfile and GitLab CI configuration and searching in standard location for Eigen.
