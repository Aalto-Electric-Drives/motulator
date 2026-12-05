Self-Commissioning
------------------

These examples demonstrate self-commissioning at standstill, with a free shaft and without a motion sensor. Induction machines are identified by means of flux-integration tests and sinusoidal tests along one axis [#Mol2021]_. The magnetic model of synchronous machines is identified by means of bipolar voltage pulses [#Hin2017]_. The identified models are then used in sensorless flux-vector control. See also the :doc:`/control/drive/self_commissioning` document.

.. rubric:: References

.. [#Mol2021] Mölsä, Tiitinen, Saarakkala, Peretti, Hinkkanen, "Standstill identification of an induction motor model including deep-bar and saturation characteristics," IEEE Trans. Ind. Appl., 2021, https://doi.org/10.1109/TIA.2021.3089458

.. [#Hin2017] Hinkkanen, Pescetto, Mölsä, Saarakkala, Pellegrino, Bojoi, "Sensorless self-commissioning of synchronous reluctance motors at standstill without rotor locking," IEEE Trans. Ind. Appl., 2017, https://doi.org/10.1109/TIA.2016.2644624
