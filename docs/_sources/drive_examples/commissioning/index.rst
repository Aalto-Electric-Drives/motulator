

.. _sphx_glr_drive_examples_commissioning:

Self-Commissioning
------------------

These examples demonstrate self-commissioning at standstill, with a free shaft and without a motion sensor. Induction machines are identified by means of flux-integration tests and sinusoidal tests along one axis [#Mol2021]_. The magnetic model of synchronous machines is identified by means of bipolar voltage pulses [#Hin2017]_. The identified models are then used in sensorless flux-vector control. See also the :doc:`/control/drive/self_commissioning` document.

.. rubric:: References

.. [#Mol2021] Mölsä, Tiitinen, Saarakkala, Peretti, Hinkkanen, "Standstill identification of an induction motor model including deep-bar and saturation characteristics," IEEE Trans. Ind. Appl., 2021, https://doi.org/10.1109/TIA.2021.3089458

.. [#Hin2017] Hinkkanen, Pescetto, Mölsä, Saarakkala, Pellegrino, Bojoi, "Sensorless self-commissioning of synchronous reluctance motors at standstill without rotor locking," IEEE Trans. Ind. Appl., 2017, https://doi.org/10.1109/TIA.2016.2644624


.. raw:: html

  <div id='sg-tag-list' class='sphx-glr-tag-list'></div>


.. raw:: html

    <div class="sphx-glr-thumbnails">

.. thumbnail-parent-div-open

.. raw:: html

    <div class="sphx-glr-thumbcontainer" tooltip="This example simulates the standstill identification [#Mol2021]_ of a 2.2-kW induction machine (IM), whose parameters are based on the measured data in [#Qu2012]_. The phase currents are measured with offsets and noise. The identified model is then used in sensorless flux-vector control (FVC) in the field-weakening region.">

.. only:: html

  .. image:: /drive_examples/commissioning/images/thumb/sphx_glr_plot_2kw_im_standstill_thumb.png
    :alt:

  :doc:`/drive_examples/commissioning/plot_2kw_im_standstill`

.. raw:: html

      <div class="sphx-glr-thumbnail-title">2.2-kW IM, standstill identification, FVC</div>
    </div>


.. raw:: html

    <div class="sphx-glr-thumbcontainer" tooltip="This example simulates the standstill identification of the saturation characteristics of a 2.2-kW synchronous reluctance machine (SyRM) [#Hin2017]_. The machine data, the test voltages, and the current limits are taken from the same paper. The shaft is free, and no motion sensor is used. First, the direction of the d axis is estimated from the saliency at low currents. Then, the machine is fed with bipolar voltage pulses, first along the d axis, then along the q axis, and finally along both axes. The stator flux linkage is computed by integrating the induced voltage, and an algebraic saturation model is fitted to the current and flux linkage samples by means of linear least squares. The fitted model and the identified resistance are then used in sensorless flux-vector control (FVC).">

.. only:: html

  .. image:: /drive_examples/commissioning/images/thumb/sphx_glr_plot_2kw_syrm_standstill_thumb.png
    :alt:

  :doc:`/drive_examples/commissioning/plot_2kw_syrm_standstill`

.. raw:: html

      <div class="sphx-glr-thumbnail-title">2.2-kW saturated SyRM, standstill identification, FVC</div>
    </div>


.. raw:: html

    <div class="sphx-glr-thumbcontainer" tooltip="This example simulates the standstill identification [#Mol2021]_ of a 5.6-kW induction machine (IM), whose model includes the deep-bar effect, the saturation of the main flux and of the leakage flux, and their cross-saturation. After the flux-integration tests [#Ert2019]_, two sweeps of sinusoidal steps are run on a DC bias. A frequency sweep with a small amplitude identifies the cage impedance, and an amplitude sweep at a constant frequency shows how the leakage inductance decreases as the current increases. The identified model is used in sensorless flux-vector control (FVC).">

.. only:: html

  .. image:: /drive_examples/commissioning/images/thumb/sphx_glr_plot_6kw_im_leakage_standstill_thumb.png
    :alt:

  :doc:`/drive_examples/commissioning/plot_6kw_im_leakage_standstill`

.. raw:: html

      <div class="sphx-glr-thumbnail-title">5.6-kW IM, standstill identification with leakage saturation, FVC</div>
    </div>


.. raw:: html

    <div class="sphx-glr-thumbcontainer" tooltip="This example simulates the self-commissioning of a 5.6-kW permanent-magnet synchronous reluctance machine (PM-SyRM, Baldor ECS101M0H7EF4). The shaft is free, and no motion sensor is used. First, the direction of the d axis is estimated from the saliency at low currents, and the direction of the PMs is resolved from the rotation caused by the PM torque. Then, the saturation characteristics are identified at standstill by means of bipolar voltage pulses [#Hin2017]_, and an algebraic saturation model [#Lel2024]_ is fitted to the current and flux linkage samples. The PM-flux linkage induces no voltage at standstill, so only its rough estimate is available for the model. The estimate is corrected by means of the PM-flux adaptation of the observer [#Tuo2018]_ in sensorless flux-vector control (FVC), and the model is fitted again with the corrected estimate. The model is compared with the data measured using the constant-speed test. Finally, sensorless FVC is simulated using the refitted model.">

.. only:: html

  .. image:: /drive_examples/commissioning/images/thumb/sphx_glr_plot_6kw_pmsyrm_standstill_thumb.png
    :alt:

  :doc:`/drive_examples/commissioning/plot_6kw_pmsyrm_standstill`

.. raw:: html

      <div class="sphx-glr-thumbnail-title">5.6-kW PM-SyRM, standstill identification, FVC</div>
    </div>


.. thumbnail-parent-div-close

.. raw:: html

    </div>


.. toctree::
   :hidden:

   /drive_examples/commissioning/plot_2kw_im_standstill
   /drive_examples/commissioning/plot_2kw_syrm_standstill
   /drive_examples/commissioning/plot_6kw_im_leakage_standstill
   /drive_examples/commissioning/plot_6kw_pmsyrm_standstill

