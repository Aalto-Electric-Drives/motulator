

.. _sphx_glr_drive_examples_signal_inj:

Signal Injection
----------------

These examples demonstrate square-wave signal injection for low-speed operation [#Yoo2011]_, with the demodulation according to [#Kim2012]_. Cross-saturation errors are compensated for using flux maps [#Cap2001]_. A phase-locked loop is used to track the rotor position. For a wider speed range, signal injection could be combined with a model-based observer.

.. rubric:: References

.. [#Yoo2011] Yoon, Sul, Morimoto, Ide, "High-bandwidth sensorless algorithm for AC machines based on square-wave-type voltage injection," IEEE Trans. Ind. Appl., 2011, https://doi.org/10.1109/TIA.2011.2126552

.. [#Kim2012] Kim, Ha, Sul, "PWM switching frequency signal injection sensorless method in IPMSM," IEEE Trans. Ind. Appl., 2012, https://doi.org/10.1109/TIA.2012.2210175

.. [#Cap2001] Capecchi, Guglielmi, Pastorelli, Vagati, "Position-sensorless control of the transverse-laminated synchronous reluctance motor," IEEE Trans. Ind. Appl., 2001, https://doi.org/10.1109/28.968190


.. raw:: html

  <div id='sg-tag-list' class='sphx-glr-tag-list'></div>


.. raw:: html

    <div class="sphx-glr-thumbnails">

.. thumbnail-parent-div-open

.. raw:: html

    <div class="sphx-glr-thumbcontainer" tooltip="This example simulates sensorless vector control of a 2.2-kW interior permanent-magnet synchronous machine (IPMSM) drive. Square-wave signal injection with a simple phase-locked loop is used.">

.. only:: html

  .. image:: /drive_examples/signal_inj/images/thumb/sphx_glr_plot_2kw_ipmsm_signal_inj_thumb.png
    :alt:

  :doc:`/drive_examples/signal_inj/plot_2kw_ipmsm_signal_inj`

.. raw:: html

      <div class="sphx-glr-thumbnail-title">2.2-kW IPMSM, signal injection</div>
    </div>


.. raw:: html

    <div class="sphx-glr-thumbcontainer" tooltip="This example simulates sensorless vector control of a saturated 6.7-kW synchronous reluctance machine (SyRM). Square-wave signal injection with a simple phase-locked loop is used, as in /drive_examples/signal_inj/plot_2kw_ipmsm_signal_inj. Cross-saturation errors are compensated for using flux maps.">

.. only:: html

  .. image:: /drive_examples/signal_inj/images/thumb/sphx_glr_plot_7kw_syrm_signal_inj_thumb.png
    :alt:

  :doc:`/drive_examples/signal_inj/plot_7kw_syrm_signal_inj`

.. raw:: html

      <div class="sphx-glr-thumbnail-title">6.7-kW saturated SyRM, signal injection</div>
    </div>


.. thumbnail-parent-div-close

.. raw:: html

    </div>


.. toctree::
   :hidden:

   /drive_examples/signal_inj/plot_2kw_ipmsm_signal_inj
   /drive_examples/signal_inj/plot_7kw_syrm_signal_inj

