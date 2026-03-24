""" 
11_robust_tuning_with_simulation
--------------------------------
Controller tuning to satisfy a robustness criteria with simulation

Note that this example necessitates the mbc3 through either pyFAST or WEIS
pyFAST is the easiest to install by cloning https://github.com/OpenFAST/openfast_toolbox and 
running ``python setup.py develop`` from your conda environment

In this example:

* setup ROSCO's robust tuning methods for the IEA15MW on the UMaine Semi-sub
* run a the standard tuning method to find k_float
* run robust tuning to find omega_pc schedule satisfy a prescribed stability margin
* Tune ROSCO's pitch controller using omega_pc schedule
* Run OpenFAST simulation to validate the controller
"""
import os
import numpy as np
from rosco import discon_lib_path
from rosco.toolbox.inputs.validation import load_rosco_yaml
from rosco.toolbox.linear.robust_scheduling import rsched_driver, load_linturb
from rosco.toolbox.linear.lin_vis import lin_plotting
from rosco.toolbox import turbine as ROSCO_turbine
from rosco.toolbox import controller as ROSCO_controller
from rosco.toolbox import utilities as ROSCO_utilities
from rosco.toolbox.ofTools.fast_io import output_processing
from rosco.toolbox.ofTools.case_gen.CaseLibrary import set_channels
from rosco.toolbox.ofTools.case_gen.runFAST_pywrapper import runFAST_pywrapper, runFAST_pywrapper_batch
from rosco.toolbox.ofTools.case_gen.CaseGen_General import CaseGen_General
from openfast_io.FAST_reader import InputReader_OpenFAST

OPENFAST_EXE = r"C:\Users\absaa3656\Documents\PhD\openfast-4.1.2\OpenFAST v4.1.2\openfast_x64.exe"

def setup_directories():
    """Setup all required directories and return paths"""
    this_dir = os.path.dirname(os.path.abspath(__file__))
    tune_dir = os.path.join(this_dir, '..', 'Tune_Cases')
    example_out_dir = os.path.join(this_dir, '..', 'output', 'examples_damage_blade_15W')
    template_dir = os.path.join(this_dir, '..', 'Templates')
    wind_dir = os.path.join(this_dir, '..', 'windcond')
    blade_dir = os.path.join(this_dir, '..', 'blade_damage_cases')
    
    os.makedirs(example_out_dir, exist_ok=True)
    os.makedirs(template_dir, exist_ok=True)
    
    return this_dir, tune_dir, example_out_dir, template_dir, wind_dir

def tune_controller(yaml_file, use_robust=True):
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
    Manually configures OpenFAST output channels by turning everything off, 
    then selectively enabling only the requested channels with exact casing.
    """
    if 'outlist' not in fst_vt:
        fst_vt['outlist'] = {}

    # 1. Turn off EVERY output channel in EVERY module
    for module in fst_vt['outlist'].keys():
        for channel in fst_vt['outlist'][module].keys():
            fst_vt['outlist'][module][channel] = False
            
    # 2. Turn ON exact ElastoDyn channels
    ed_channels = [
    "Azimuth", "BldPitch1", "BldPitch2", "BldPitch3", "GenSpeed",
    "LSSGagMya", "LSSGagMza", "LSSTipMys", "LSSTipMzs", "LSShftFys", "LSShftFzs",
    "NacYaw", "NcIMUTAxs", "NcIMUTAys", "NcIMUTAzs",
    "PtfmHeave", "PtfmPitch", "PtfmRoll", "PtfmSurge", "PtfmSway", "PtfmYaw",
    ]

    if 'ElastoDyn' in fst_vt['outlist']:
        for ch in ed_channels:
            if ch in fst_vt['outlist']['ElastoDyn']:
                fst_vt['outlist']['ElastoDyn'][ch] = True

    # 3. Turn ON exact BeamDyn_Nodes channels (using exact casing)
    bd_nodes_channels = [
        "TDxr", "TDyr", "TDzr", "TAxl", "TAyl", "TAzl"
    ]
    if 'BeamDyn_Nodes' in fst_vt['outlist']:
        for ch in bd_nodes_channels:
            if ch in fst_vt['outlist']['BeamDyn_Nodes']:
                fst_vt['outlist']['BeamDyn_Nodes'][ch] = True
    
    # 4. Turn ON ServoDyn channels
    sd_channels = ["GenPwr", "GenTq"]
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

    return fst_vt


def run_simulation(case_name, case_inputs, path_params, controller, turbine, controller_type='Robust'):
    """Run OpenFAST simulation with specified controller"""
    this_dir, tune_dir, example_out_dir, template_dir, wind_dir = setup_directories()

    discon_vt = ROSCO_utilities.DISCON_dict(
        turbine, 
        controller, 
        txt_filename=os.path.join(tune_dir, path_params['FAST_directory'], path_params['rotor_performance_filename'])
    )
    
    for discon_input in discon_vt:
        case_inputs[('DISCON_in', discon_input)] = {'vals': [discon_vt[discon_input]], 'group': 0}

    run_dir = os.path.join(example_out_dir, f'Sim_{case_name}')
    os.makedirs(run_dir, exist_ok=True)
    case_list, case_name_list = CaseGen_General(case_inputs, dir_matrix=run_dir, namebase=case_name)

    fast_dir = os.path.realpath(os.path.join(tune_dir, path_params['FAST_directory']))
    
    # 1. Read the raw OpenFAST files manually
    reader = InputReader_OpenFAST()
    reader.FAST_directory = fast_dir
    reader.FAST_InputFile = path_params['FAST_InputFile']
    reader.execute()
    
    # 2. Reconfigure outputs using the dedicated function
    fst_vt = configure_output_channels(reader.fst_vt)

    fastBatch = runFAST_pywrapper_batch()
    
    fastBatch.FAST_directory = fast_dir
    fastBatch.FAST_InputFile = path_params['FAST_InputFile']
    
    # 3. Give the wrapper our hacked dictionary
    fastBatch.fst_vt = fst_vt
    fastBatch.channels = {}  # LEAVE EMPTY so the wrapper doesn't undo our work
    
    fastBatch.FAST_runDirectory = run_dir
    fastBatch.case_list = case_list
    fastBatch.case_name_list = case_name_list
    fastBatch.debug_level = 2
    fastBatch.FAST_exe = OPENFAST_EXE
    
    fastBatch.run_serial()


def get_condition_params(wind_speed, case_inputs):
    """
    Injects steady wind and no-wave (WaveMod=0) environmental settings
    into case_inputs for a given wind speed (m/s).

    Parameters
    ----------
    wind_speed  : float  – hub-height wind speed in m/s
    case_inputs : dict   – existing case_inputs dictionary to update

    Returns
    -------
    case_inputs : dict   – updated dictionary
    """
    tmax_val = 5.0

    # --- Time / numerics ---
    case_inputs[('Fst', 'TMax')] = {'vals': [tmax_val], 'group': 0}
    case_inputs[('Fst', 'DT')]   = {'vals': [0.001],    'group': 0}

    # --- InflowWind: steady (WindType 1 = Uniform, constant) ---
    case_inputs[('InflowWind', 'WindType')]   = {'vals': [1],          'group': 0}
    case_inputs[('InflowWind', 'HWindSpeed')] = {'vals': [wind_speed], 'group': 0}
    case_inputs[('InflowWind', 'RefHt')]      = {'vals': [150.0],      'group': 0}

    # --- SeaState: no waves ---
    case_inputs[('SeaState', 'WaveMod')]  = {'vals': [0],        'group': 0}  # 0 = still water
    case_inputs[('SeaState', 'WaveHs')]   = {'vals': [0.0],      'group': 0}
    case_inputs[('SeaState', 'WaveTp')]   = {'vals': [1.0],      'group': 0}  # irrelevant when WaveMod=0
    case_inputs[('SeaState', 'WaveTMax')] = {'vals': [tmax_val], 'group': 0}

    return case_inputs


def output_format(case_inputs):
    ### OUTPUT FILE SETTINGS
    case_inputs[('AeroDyn',   'BldNd_BladesOut')] = {'vals': [0], 'group': 0}
    case_inputs[('ElastoDyn', 'BldNd_BladesOut')] = {'vals': [0], 'group': 0}
    return case_inputs


def run_example():
    this_dir, tune_dir, example_out_dir, template_dir, wind_dir = setup_directories()
    yaml_file = os.path.join(tune_dir, 'IEA15MW_robust.yaml')

    # Choose controller type
    use_robust = False

    # Tune controller once (reused across all wind speed cases)
    path_params, controller, turbine = tune_controller(yaml_file, use_robust)
    controller_type = 'Robust' if use_robust else 'Standard'

    # Steady wind speed sweep: 3, 5, 7, ..., 23 m/s  (step = 2)
    wind_speeds = np.arange(3, 25, 2)   # [3, 5, 7, 9, 11, 13, 15, 17, 19, 21, 23]

    TURBINE_NAME = "IEA15MW"

    for ws in wind_speeds:
        print(f"\n{'='*60}")
        print(f"  Running steady wind case: {ws} m/s")
        print(f"{'='*60}")

        # Fresh case_inputs for every wind speed
        case_inputs = {}
        case_inputs[('ServoDyn', 'DLL_FileName')] = {'vals': [discon_lib_path], 'group': 0}
        case_inputs[('ServoDyn', 'PCMode')]        = {'vals': [5],              'group': 0}
        case_inputs[('ServoDyn', 'VSContrl')]      = {'vals': [5],              'group': 0}
        case_inputs[('ServoDyn', 'YCMode')]        = {'vals': [0],              'group': 0}

        # Apply steady wind + no-wave conditions
        case_inputs = get_condition_params(ws, case_inputs)

        # Output format settings
        case_inputs = output_format(case_inputs)

        # Descriptive case name
        case_name = f"{TURBINE_NAME}_SteadyWS{ws:02d}"

        # Run simulation
        run_simulation(case_name, case_inputs, path_params, controller, turbine, controller_type)


if __name__ == '__main__':
    run_example()