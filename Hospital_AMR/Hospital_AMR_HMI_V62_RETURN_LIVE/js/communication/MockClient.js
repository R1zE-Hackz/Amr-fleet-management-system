class MockClient { constructor(){this.connected=false;} async connect(){return false;} async readTags(){return null;} async writeTag(){return false;} }
