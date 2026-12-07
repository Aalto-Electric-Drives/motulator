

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

    <div class="sphx-glr-thumbcontainer" tooltip="This example simulates the standstill identification of a 2.2-kW synchronous reluctance machine (SyRM) with a free shaft [#Hin2017]_, whose data, test voltages, and current limits are taken from the same paper. After the d axis is located from the saliency, the stator resistance and the voltage error of the converter are identified [#Bed2015]_, and a saturation model is fitted to the flux linkages of bipolar voltage pulse tests. The identified model is used in sensorless flux-vector control (FVC).">

.. only:: html

  .. image:: /drive_examples/commissioning/images/thumb/sphx_glr_plot_2kw_syrm_standstill_thumb.png
    :alt:

  :doc:`/drive_examples/commissioning/plot_2kw_syrm_standstill`

.. raw:: html

      <div class="sphx-glr-thumbnail-title">2.2-kW saturated SyRM, standstill identification, FVC</div>
    </div>


.. raw:: html

    <div class="sphx-glr-thumbcontainer" tooltip="This example simulates the standstill identification [#Mol2021]_ of a 5.6-kW induction machine (IM), whose model includes the deep-bar effect, the saturation of the main flux and of the leakage flux, and their cross-saturation. The voltage error of the converter is identified first and compensated for in the other tests and in the control. After the flux-integration tests [#Ert2019]_, a frequency sweep of sinusoidal steps on a DC bias identifies the cage impedance, and an amplitude sweep shows how the leakage inductance decreases as the current increases. The identified model is used in sensorless flux-vector control (FVC).">

.. only:: html

  .. image:: /drive_examples/commissioning/images/thumb/sphx_glr_plot_6kw_im_leakage_standstill_thumb.png
    :alt:

  :doc:`/drive_examples/commissioning/plot_6kw_im_leakage_standstill`

.. raw:: html

      <div class="sphx-glr-thumbnail-title">5.6-kW IM, standstill identification with leakage saturation, FVC</div>
    </div>


.. raw:: html

    <div class="sphx-glr-thumbcontainer" tooltip="This example simulates the self-commissioning of a 5.6-kW permanent-magnet synchronous reluctance machine (PM-SyRM, Baldor ECS101M0H7EF4) with a free shaft. After the d axis and the direction of the PMs are located, the stator resistance and the voltage error of the converter are identified [#Bed2015]_, and a saturation model [#Lel2024]_ is fitted to the flux linkages of bipolar voltage pulse tests [#Hin2017]_. The PM-flux linkage, which induces no voltage at standstill, is estimated in a run of sensorless flux-vector control (FVC) with the PM-flux adaptation [#Tuo2018]_. The model is then refitted, compared with measured data, and used in sensorless FVC.">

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

