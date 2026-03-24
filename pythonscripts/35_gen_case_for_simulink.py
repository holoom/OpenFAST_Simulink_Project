""" 
OpenFAST to Simulink: System Identification & MBC3 Setup
--------------------------------
Builds an OpenFAST model initialized at a hardcoded Operating Point (OP) 
and configured to accept perturbation inputs (Pitch, Torque) from Simulink.
Outputs are restricted to channels required for MBC3 and Model ID.
"""
import os
import numpy as np
from rosco import discon_lib_path
from rosco.toolbox.inputs.validation import load_rosco_yaml
from rosco.toolbox.linear.robust_scheduling import rsched_driver
from rosco.toolbox.ofTools.case_gen.runFAST_pywrapper import runFAST_pywrapper_batch
from rosco.toolbox.ofTools.case_gen.CaseGen_General import CaseGen_General
from openfast_io.FAST_reader import InputReader_OpenFAST
from rosco.toolbox import turbine as ROSCO_turbine
from rosco.toolbox import controller as ROSCO_controller
from rosco.toolbox import utilities as ROSCO_utilities

OPENFAST_EXE  = r"C:\Users\absaa3656\Documents\PhD\openfast-4.1.2\OpenFAST v4.1.2\openfast_x64.exe"

def setup_directories():
    """Setup all required directories and return paths"""
    this_dir = os.path.dirname(os.path.abspath(__file__))
    tune_dir = os.path.join(this_dir, '..', 'Tune_Cases')
    example_out_dir = os.path.join(this_dir, '..', 'output', 'examples_from_simulink')
    template_dir = os.path.join(this_dir, '..', 'Templates')
    wind_dir = os.path.join(this_dir, '..', 'windcond')
    
    os.makedirs(example_out_dir, exist_ok=True)
    os.makedirs(template_dir, exist_ok=True)
    
    return this_dir, tune_dir, example_out_dir, template_dir, wind_dir

def tune_controller(yaml_file, use_robust=False):
    """Tune controller - either robust or standard"""
    this_dir, tune_dir, example_out_dir, template_dir, wind_dir = setup_directories()

    inps = load_rosco_yaml(yaml_file)
    path_params = inps['path_params']
    turbine_params = inps['turbine_params']
    controller_params = inps['controller_params']

    turbine = ROSCO_turbine.Turbine(turbine_params)
    controller = ROSCO_controller.Controller(controller_params)

    turbine.load_from_fast(
        path_params['FAST_InputFile'],
        os.path.join(tune_dir, path_params['FAST_directory']),
        rot_source='txt',
        txt_filename=os.path.join(tune_dir, path_params['rotor_performance_filename'])
    )

    controller.tune_controller(turbine)

    if use_robust:
        linmodel_tuning = inps['linmodel_tuning']
        path_params['FAST_directory'] = os.path.join(tune_dir, path_params['FAST_directory'])

        k_float = controller.Kp_float

        opt_options = {
            'driver': 'optimization',
            'windspeed': controller_params['U_pc'],
            'stability_margin': linmodel_tuning['stability_margin'],
            'omega': [linmodel_tuning['omega_pc']['min'], linmodel_tuning['omega_pc']['max']],
            'k_float': [k_float]
        }

        options = {
            'linturb_options': linmodel_tuning,
            'ROSCO_options': {
                'path_params': path_params,
                'turbine_params': turbine_params,
                'controller_params': controller_params
            },
            'path_options': {
                'output_dir': example_out_dir,
                'output_name': '11_robust_scheduling'
            },
            'opt_options': opt_options
        }

        options['linturb_options']['linfile_path'] = os.path.join(
            tune_dir, options['linturb_options']['linfile_path']
        )

        sd = rsched_driver(options)
        sd.setup()
        sd.execute()

        controller.omega_pc = sd.omegas
        controller.zeta_pc = np.ones(len(opt_options['windspeed'])) * controller.zeta_pc
        controller.tune_controller(turbine)

        discon_file = os.path.join(template_dir, 'DISCON_Robust_Tuned.IN')
    else:
        discon_file = os.path.join(template_dir, 'DISCON_Standard.IN')

    ROSCO_utilities.write_DISCON(
        turbine,
        controller,
        param_file=discon_file,
        txt_filename=path_params['rotor_performance_filename']
    )

    return path_params, controller, turbine

def configure_output_channels(fst_vt):
    """
    Manually configures OpenFAST output channels for Model Identification
    and MBC3 processing.
    """
    if 'outlist' not in fst_vt:
        fst_vt['outlist'] = {}

    # 1. Turn off EVERY output channel in EVERY module
    for module in fst_vt['outlist'].keys():
        for channel in fst_vt['outlist'][module].keys():
            fst_vt['outlist'][module][channel] = False
            
    # 2. Turn ON exact ElastoDyn channels for Model ID and MBC3
    ed_channels = [
        "Azimuth",
        "BldPitch1",
        "BldPitch2",
        "BldPitch3",
        "GenSpeed",
        "IPDefl1",
        "LSSGagMya",
        "LSSGagMza",
        "LSSTipMys",
        "LSSTipMzs",
        "LSShftFys",
        "LSShftFzs",
        "NacYaw",
        "NcIMUTAxs",
        "NcIMUTAys",
        "NcIMUTAzs",
        "NcIMURAys",
        "OoPDefl1",
        "PtfmHeave",
        "PtfmPitch",
        "PtfmRoll",
        "PtfmSurge",
        "PtfmSway",
        "PtfmYaw",
        "RootFxb1",
        "RootFxb2",
        "RootFxb3",
        "RootFxc1",
        "RootFxc2",
        "RootFxc3",
        "RootFyb1",
        "RootFyb2",
        "RootFyb3",
        "RootFyc1",
        "RootFyc2",
        "RootFyc3",
        "RootFzb1",
        "RootFzb2",
        "RootFzb3",
        "RootFzc1",
        "RootFzc2",
        "RootFzc3",
        "RootMxb1",
        "RootMxb2",
        "RootMxb3",
        "RootMxc1",
        "RootMxc2",
        "RootMxc3",
        "RootMyb1",
        "RootMyb2",
        "RootMyb3",
        "RootMyc1",
        "RootMyc2",
        "RootMyc3",
        "RootMzb1",
        "RootMzb2",
        "RootMzb3",
        "RootMzc1",
        "RootMzc2",
        "RootMzc3",
        "RotSpeed",
        "RotThrust",
        "RotTorq",
        "TTDspTwst",
        "TipDxb1",
        "TipDxb2",
        "TipDxb3",
        "TipDxc1",
        "TipDxc2",
        "TipDxc3",
        "TipDyb1",
        "TipDyb2",
        "TipDyb3",
        "TipDyc1",
        "TipDyc2",
        "TipDyc3",
        "TipDzb1",
        "TipDzb2",
        "TipDzb3",
        "TipDzc1",
        "TipDzc2",
        "TipDzc3",
        "TwHt1TPxi",
        "TwHt1TPyi",
        "TwrBsFxt",
        "TwrBsFyt",
        "TwrBsFzt",
        "TwrBsMxt",
        "TwrBsMyt",
        "TwrBsMzt",
        "TwstDefl1",
        "YawBrFxp",
        "YawBrFyp",
        "YawBrFzp",
        "YawBrMxp",
        "YawBrMyp",
        "YawBrMzp",
        "YawBrTDxt",
        "YawBrTDyt"
    ]
    if 'ElastoDyn' in fst_vt['outlist']:
        for ch in ed_channels:
            if ch in fst_vt['outlist']['ElastoDyn']:
                fst_vt['outlist']['ElastoDyn'][ch] = True

    # 3. Turn ON ServoDyn channels
    sd_channels = ["GenPwr", "GenTq"]        # Generator Power & Torque
    if 'ServoDyn' in fst_vt['outlist']:
        for ch in sd_channels:
            if ch in fst_vt['outlist']['ServoDyn']:
                fst_vt['outlist']['ServoDyn'][ch] = True
    # 5. Turn ON InflowWind - wind speed in X direction only
    ifw_channels = ["Wind1VelX"]

    if 'InflowWind' in fst_vt['outlist']:
        for ch in ifw_channels:
            if ch in fst_vt['outlist']['InflowWind']:
                fst_vt['outlist']['InflowWind'][ch] = True

    # 6. Turn ON SeaState wave elevation channel
    ss_channels = ["WaveElev"]
    if 'SeaState' in fst_vt['outlist']:
        for ch in ss_channels:
            if ch in fst_vt['outlist']['SeaState']:
                fst_vt['outlist']['SeaState'][ch] = True

    return fst_vt

def run_simulation(case_name, case_inputs, path_params, controller, turbine):
    """Run OpenFAST simulation with specified controller"""
    this_dir, tune_dir, example_out_dir, template_dir, wind_dir = setup_directories()

    # Generate DISCON parameters from tuned controller
    discon_vt = ROSCO_utilities.DISCON_dict(
        turbine,
        controller,
        txt_filename=os.path.join(tune_dir, path_params['FAST_directory'], path_params['rotor_performance_filename'])
    )

    for discon_input in discon_vt:
        case_inputs[('DISCON_in', discon_input)] = {'vals': [discon_vt[discon_input]], 'group': 0}

    run_dir = os.path.join(example_out_dir, f'{case_name}')
    os.makedirs(run_dir, exist_ok=True)

    case_list, case_name_list = CaseGen_General(case_inputs, dir_matrix=run_dir, namebase=case_name)

    fast_dir = os.path.realpath(os.path.join(tune_dir, path_params['FAST_directory']))

    # 1. Read raw files
    reader = InputReader_OpenFAST()
    reader.FAST_directory = fast_dir
    reader.FAST_InputFile = path_params['FAST_InputFile']
    reader.execute()

    # 2. Hack outputs for System ID
    fst_vt = configure_output_channels(reader.fst_vt)

    fastBatch = runFAST_pywrapper_batch()
    fastBatch.FAST_directory = fast_dir
    fastBatch.FAST_InputFile = path_params['FAST_InputFile']
    fastBatch.fst_vt = fst_vt
    fastBatch.channels = {} # Leave empty to protect hacked dictionary
    fastBatch.FAST_runDirectory = run_dir
    fastBatch.case_list = case_list
    fastBatch.case_name_list = case_name_list
    fastBatch.debug_level = 2
    fastBatch.FAST_exe = OPENFAST_EXE

    fastBatch.run_serial()

def setup_simulink_case(condition_params, case_inputs):
    """
    Configure OpenFAST for Simulink System ID.
    Disables internal linearization and hooks inputs to Simulink (Mode 4).
    """
    ws = float(condition_params.get('wind_speed', 11.0))
    sim_time = float(condition_params.get('sim_time', 600)) # Time for perturbation tests
    
    # =====================================================================
    # HARDCODED OPERATING POINT (UPDATE THESE FROM YOUR .LIN FILE)
    # =====================================================================
    op_RotSpeed   = 7.56      # rpm (Example)
    op_BlPitch    = 6.1       # deg (Example)
    op_PtfmSurge  = 17.5      # meters (Example)
    op_PtfmPitch  = 3.4       # deg (Example)
    op_PtfmYaw    = 0.0       # deg
    # op_TTDspFA    = 0.5       # meters (Tower FA displacement)
    # =====================================================================

    # ===== MAIN FST FILE =====
    case_inputs[('Fst', 'TMax')] = {'vals': [sim_time], 'group': 0}
    case_inputs[('Fst', 'DT')] = {'vals': [0.025], 'group': 0}
    
    # TURN OFF internal linearization and steady-state calculation
    case_inputs[('Fst', 'Linearize')] = {'vals': ['False'], 'group': 0}
    case_inputs[('Fst', 'CalcSteady')] = {'vals': ['False'], 'group': 0}

    # ===== INFLOWWIND FILE =====
    case_inputs[('InflowWind', 'WindType')] = {'vals': [1], 'group': 0}  # Steady wind
    case_inputs[('InflowWind', 'HWindSpeed')] = {'vals': [ws], 'group': 0}
    case_inputs[('InflowWind', 'RefHt')] = {'vals': [150.0], 'group': 0}

    # ===== Aero FILE =====
    # case_inputs[('AeroDyn', 'Skew_Mod')] = {'vals': [1], 'group': 0} 
    # case_inputs[('AeroDyn', 'Wake_Mod')] = {'vals': [1], 'group': 0} 
    # case_inputs[('AeroDyn', 'DBEMT_Mod')] = {'vals': [1], 'group': 0} 
    # case_inputs[('AeroDyn', 'UA_Mod')] = {'vals': [0], 'group': 0}

    # ===== SERVODYN FILE =====
    # MODE 4 Hooks OpenFAST inputs to Simulink
    case_inputs[('ServoDyn', 'PCMode')]   = {'vals': [5], 'group': 0}  # Pitch control from Simulink
    case_inputs[('ServoDyn', 'VSContrl')] = {'vals': [5], 'group': 0}  # Generator Torque from Simulink
    case_inputs[('ServoDyn', 'YCMode')]   = {'vals': [5], 'group': 0}  # Yaw control OFF

    # ===== ELASTODYN FILE =====
    # Enable key DOFs for FOWT
    case_inputs[('ElastoDyn', 'GenDOF')] = {'vals': ['True'], 'group': 0}      # Generator
    case_inputs[('ElastoDyn', 'PtfmSgDOF')] = {'vals': ['True'], 'group': 0}    # Platform Surge
    case_inputs[('ElastoDyn', 'PtfmPDOF')] = {'vals': ['True'], 'group': 0}    # Platform Pitch

    # Disabled DOFs
    # case_inputs[('ElastoDyn', 'FlapDOF1')] = {'vals': ['False'], 'group': 0}
    # case_inputs[('ElastoDyn', 'FlapDOF2')] = {'vals': ['False'], 'group': 0}
    # case_inputs[('ElastoDyn', 'EdgeDOF')] = {'vals': ['False'], 'group': 0}
    # case_inputs[('ElastoDyn', 'TeetDOF')] = {'vals': ['False'], 'group': 0}
    # case_inputs[('ElastoDyn', 'DrTrDOF')] = {'vals': ['False'], 'group': 0}
    case_inputs[('ElastoDyn', 'YawDOF')] = {'vals': ['False'], 'group': 0}
    # case_inputs[('ElastoDyn', 'TwFADOF1')] = {'vals': ['False'], 'group': 0}
    # case_inputs[('ElastoDyn', 'TwFADOF2')] = {'vals': ['False'], 'group': 0}
    # case_inputs[('ElastoDyn', 'TwSSDOF1')] = {'vals': ['False'], 'group': 0}
    # case_inputs[('ElastoDyn', 'TwSSDOF2')] = {'vals': ['False'], 'group': 0}
    # case_inputs[('ElastoDyn', 'PtfmSwDOF')] = {'vals': ['False'], 'group': 0}
    # case_inputs[('ElastoDyn', 'PtfmHvDOF')] = {'vals': ['False'], 'group': 0}
    # case_inputs[('ElastoDyn', 'PtfmRDOF')] = {'vals': ['False'], 'group': 0}
    # case_inputs[('ElastoDyn', 'PtfmYDOF')] = {'vals': ['False'], 'group': 0}
    

    # INJECT HARDCODED OPERATING POINT
    case_inputs[('ElastoDyn', 'RotSpeed')] = {'vals': [op_RotSpeed], 'group': 0}
    case_inputs[('ElastoDyn', 'BlPitch1')] = {'vals': [op_BlPitch], 'group': 0}
    case_inputs[('ElastoDyn', 'BlPitch2')] = {'vals': [op_BlPitch], 'group': 0}
    case_inputs[('ElastoDyn', 'BlPitch3')] = {'vals': [op_BlPitch], 'group': 0}
    case_inputs[('ElastoDyn', 'PtfmSurge')] = {'vals': [op_PtfmSurge], 'group': 0}
    case_inputs[('ElastoDyn', 'PtfmPitch')] = {'vals': [op_PtfmPitch], 'group': 0}
    case_inputs[('ElastoDyn', 'PtfmYaw')] = {'vals': [op_PtfmYaw], 'group': 0}

    # ===== HYDRODYN/SEASTATE FILE =====
    case_inputs[('SeaState', 'WaveMod')] = {'vals': [0], 'group': 0}  # No waves for steady state
    # case_inputs[('SeaState', 'WvDiffQTF')] = {'vals': ['False'], 'group': 0} 
    # case_inputs[('SeaState', 'WvSumQTF')] = {'vals': ['False'], 'group': 0} 
    
    # case_inputs[('HydroDyn', 'ExctnMod')] = {'vals': [0], 'group': 0} 
    # case_inputs[('HydroDyn', 'RdtnMod')] = {'vals': [0], 'group': 0} 
    # case_inputs[('HydroDyn', 'DiffQTF')] = {'vals': [0], 'group': 0} 

    return case_inputs

def run_example():
    this_dir, tune_dir, example_out_dir, template_dir, wind_dir = setup_directories()
    
    yaml_file = os.path.join(tune_dir, 'IEA15MW_OP.yaml')

    path_params, controller, turbine = tune_controller(yaml_file, use_robust=False)
    # Create case inputs
    case_inputs = {}
    
    ws = 12.0 
    condition_params = {
        'wind_speed': ws,
        'sim_time': 2000 # 10 minutes of perturbation in Simulink
    }
    
    # Configure for Simulink
    case_inputs = setup_simulink_case(condition_params, case_inputs)
    
    case_name = f'15MW_UMaineSemi_Simulink_WS_{int(ws):02d}'
    run_simulation(case_name, case_inputs, path_params, controller, turbine)

if __name__ == '__main__':
    run_example()