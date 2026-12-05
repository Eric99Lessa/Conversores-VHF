# DCM modelling articles

Reading list for the DCM modelling study (`task_plan.md`, #2): making the GSSAM follow the switching
model when a phase current reaches zero (buck: true DCM with the diode legs; bidirectional: dead-time
intervals carried by the diode of the current's sign). As in `../README.md`, the PDFs stay local
(`*.pdf` is ignored by git); get them from the DOI or link.

## Downloaded (open access or author copies)

| Local file | Article | Why it is here | DOI / source |
|---|---|---|---|
| `Cuk_Middlebrook_1977_unified_DCM_modelling.pdf` | S. Ćuk, R. D. Middlebrook, *A General Unified Approach to Modelling Switching DC-to-DC Converters in Discontinuous Conduction Mode*, PESC 1977 | Classic state-space averaging with the third interval d₂ (buck, boost, buck-boost) | [Caltech](https://authors.library.caltech.edu/records/2ha1v-m0h85) |
| `Maksimovic_Cuk_1991_unified_analysis_discontinuous_modes.pdf` | D. Maksimović, S. Ćuk, *A Unified Analysis of PWM Converters in Discontinuous Modes*, IEEE TPEL 6(3), 1991 | Conditions for each discontinuous mode, DCM boundary | [10.1109/63.85890](https://doi.org/10.1109/63.85890) |
| `Mao_2018_review_high_accuracy_DCM_modelling.pdf` | Y.-J. Mao, C.-S. Lam, S.-W. Sin, M.-C. Wong, R. P. Martins, *Review and Selection Strategy for High-Accuracy Modeling of PWM Converters in DCM*, J. Electr. Comput. Eng. 2018 | Review: improved state-space averaging vs circuit averaging, which d₂ constraint to use (includes Sun et al. 2001) | [10.1155/2018/3901693](https://doi.org/10.1155/2018/3901693) |
| `Kastner_2022_mode_based_averaged_model_large_transients.pdf` | A. Kastner, L. Gröll, V. Hagenmeyer, *A Mode-Based Averaged Power Converter Model for Large Transients*, IFAC-PapersOnLine 55-20, 2022 | Averaged model switching between CCM and DCM during large transients | [10.1016/j.ifacol.2022.09.122](https://doi.org/10.1016/j.ifacol.2022.09.122) |
| `Lekic_Pejovic_2014_averaged_simulation_CCM_DCM_ripple.pdf` | A. Lekić, P. Pejović, *Simulation of Switching Converters on the Level of Averaged Voltages and Currents*, J. Energy Power Sources 1(5), 2014 | Averaged switching cell for CCM and DCM (DCM if d + d₂ < 1) plus reconstruction of the ripple, the closest to the GSSAM's use | [arXiv:2604.18814](https://arxiv.org/abs/2604.18814) |
| `Arango_2013_asymmetrical_interleaved_CCM_DCM_models.pdf` | E. Arango, C. A. Ramos-Paja et al., *Asymmetrical Interleaved DC/DC Switching Converters for PV and Fuel Cell Applications – Part 2: Control-Oriented Models*, Energies 6, 2013 | Interleaved converter with phases in CCM and DCM at the same time | [10.3390/en6105570](https://doi.org/10.3390/en6105570) |
| `Fang_2012_discrete_time_DCM_boost_buck.pdf` | C.-C. Fang, *Discrete-Time Poles and Dynamics of Discontinuous Mode Boost and Buck Converters Under Various Control Schemes*, 2012 (rev. 2024) | Exact sampled-data (period-to-period) DCM model for boost and buck, like the exact-step GSSAM | [arXiv:1211.4415](https://arxiv.org/abs/1211.4415) |
| `Fang_Sanfelice_hybrid_buck_all_modes.pdf` | Y. Fang, R. G. Sanfelice, *Hybrid Control of the Buck Converter for Global Asymptotic Stabilization* | Hybrid (switched) buck model covering CCM and DCM | [preprint](https://hybrid.soe.ucsc.edu/sites/default/files/preprints/345.pdf) |
| `Madrid_2021_full_order_DCM_SEPIC_Cuk_Zeta.pdf` | E. Madrid, D. Murillo-Yarce, C. Restrepo, J. Muñoz, R. Giral, *Modelling of SEPIC, Ćuk and Zeta Converters in DCM and Performance Evaluation*, Sensors 21, 2021 | Full-order DCM model built on the diode's average current (method carries over to buck/boost) | [10.3390/s21227434](https://doi.org/10.3390/s21227434) |
| `Janke_2020_large_signal_DCM_buck_boost.pdf` | W. Janke, M. Bączek, J. Kraśniewski, M. Walczak, *Large-signal input characteristics of selected DC–DC switching converters, Part II: DCM*, Arch. Electr. Eng. 69(4), 2020 | Averaged DCM models of buck and boost with parasitic resistances vs PSpice and measurements | [10.24425/aee.2020.134631](https://doi.org/10.24425/aee.2020.134631) |
| `Guerin_RinconMora_2026_small_signal_CCM_DCM.pdf` | G. Guérin, G. A. Rincón-Mora, *Switched-Inductor DC–DC Converters: Direct Small-Signal Equivalent AC Circuit*, Electronics 15, 2026 | Small-signal model in CCM and DCM | [10.3390/electronics15051025](https://doi.org/10.3390/electronics15051025) |
| `Gutierrez_Lai_TCM_bidirectional_buck_boost.pdf` | B. Gutierrez, Z. Hou, D. Jiao, J.-S. Lai, *Practical Current Derivation Method for a Highly Accurate Variable Switching Frequency ZVS Regulation in TCM Operated Bidirectional Buck/Boost Converters* | Bidirectional leg with the current crossing zero each period, dead time / diode conduction intervals | Virginia Tech (VTechWorks) |

## Not downloaded (paywalled or blocked): get through the library

| Article | Why | DOI / source |
|---|---|---|
| J. Sun, D. M. Mitchell, M. F. Greuel, P. T. Krein, R. M. Bass, *Averaged Modeling of PWM Converters Operating in Discontinuous Conduction Mode*, IEEE TPEL 16(4), 2001 | The reference full-order DCM model: the d₂ constraint from the inductor's average current, accurate up to f_s/3 | [10.1109/63.931052](https://doi.org/10.1109/63.931052) |
| A. Davoudi, J. Jatskevich, T. De Rybel, *Numerical State-Space Average-Value Modeling of PWM DC-DC Converters Operating in DCM and CCM*, IEEE TPEL 21(4), 2006 | Average model valid across CCM and DCM, with parasitics | [10.1109/TPEL.2006.876848](https://doi.org/10.1109/TPEL.2006.876848) |
| K. T. Chau, Lam, Chan, *Spectral Modeling of Switched-Mode Power Converters in Discontinuous Conduction Mode*, IECON 1996 | Harmonic (spectral) model of DCM buck / boost / buck-boost, close to the GSSAM's harmonic expansion | [10.1109/IECON.1996.566018](https://doi.org/10.1109/IECON.1996.566018); [HKU copy](https://hub.hku.hk/bitstream/10722/45979/1/26157.pdf) (bot check blocked the download) |
| Sampled-data switched affine model of a buck converter, CCM and DCM in a unified approach, IEEE TIE (Southampton; authors and title not checked) | Exact sampled-data model covering both modes | [Southampton ePrints](https://eprints.soton.ac.uk/425377/) |
| Multiharmonic averaging of DC-DC converters (UCSB) | Multi-frequency averaging including DCM | [eScholarship](https://escholarship.org/content/qt2zv8885g/qt2zv8885g.pdf) |
