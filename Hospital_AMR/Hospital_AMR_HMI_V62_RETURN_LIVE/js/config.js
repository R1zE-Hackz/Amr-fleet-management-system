const CONFIG = {
  MODE: 'MODBUS',
  BRIDGE: { URL: 'http://127.0.0.1:3000' },
  POLL_INTERVAL: 500,
  WORLD: { X_MIN: -11, X_MAX: 11, Y_MIN: -15, Y_MAX: 15 },
  FLEET: [
    { id: 'AMR_1', role: 'UNIVERSAL', type: 'universal' },
    { id: 'AMR_2', role: 'UNIVERSAL', type: 'universal' },
    { id: 'AMR_3', role: 'UNIVERSAL', type: 'universal' }
  ]
};
